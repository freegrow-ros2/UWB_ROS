"""Mission Control GUI — Q1 UWB 드론/군집 통합 운용 창 (cfclient 풍).

탭 구성:
  1. 모드      — 호버/팔로우/군집 선택·실행/중지
  2. 테스트/상태 — 드론 수동 조종 + 실시간 상태 표
  3. 설정      — 파라미터 yaml 편집(주석 보존 저장)
  4. 앵커      — 앵커 좌표 편집·발행(RViz 시각화)·저장

3D 뷰는 mission_control.launch.py 가 함께 띄우는 RViz(mission_control.rviz)에서
본다. 본 GUI 는 명령/상태/설정/앵커를 담당한다.

드라이버(crazyflie_driver)는 사용자가 외부 터미널에서 직접 띄운다. 모드 탭의
팔로우/군집 '실행'은 모드 컨트롤러 노드만 `ros2 run` 으로 띄운다(드라이버 중복 방지).
"""

import glob
import math
import os
import sys

import yaml
from ament_index_python.packages import (
    get_package_prefix, get_package_share_directory)

from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtGui import QColor, QFont, QIcon
from python_qt_binding.QtWidgets import (
    QApplication, QButtonGroup, QComboBox, QCheckBox, QDoubleSpinBox, QFormLayout,
    QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QLineEdit,
    QMainWindow, QMessageBox, QPlainTextEdit, QPushButton, QRadioButton,
    QSpinBox, QTableWidget, QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget,
)

from q1_gui.ros_link import start_ros_link
from q1_gui.proc_manager import ManagedProcess
from q1_gui import settings_io


# 설정 탭 편집 대상 (라벨 → (q1_crazyflie/config 파일, 런타임 적용 대상 노드명))
SETTINGS_FILES = {
    '드라이버(단독) crazyflie_params': ('crazyflie_params.yaml', 'crazyflie_driver'),
    '드라이버(군집) crazyflie_params_swarm': ('crazyflie_params_swarm.yaml', 'crazyflie_driver'),
    '팔로우 drone_follow_me_params': ('drone_follow_me_params.yaml', 'drone_follow_me'),
}


def _cf_config_dir():
    return os.path.join(get_package_share_directory('q1_crazyflie'), 'config')


def _gui_config_dir():
    return os.path.join(get_package_share_directory('q1_gui'), 'config')


def _gui_icon_path():
    return os.path.join(
        get_package_share_directory('q1_gui'), 'icons', 'q1_mission_control.svg')


class MissionControl(QMainWindow):

    def __init__(self, link):
        super().__init__()
        self.link = link
        self.cf_names = link.cf_names
        self.setWindowTitle('Q1 Mission Control — UWB 드론/군집')
        self.resize(880, 620)

        self.backend_proc = ManagedProcess([])
        self.follow_proc = ManagedProcess([])
        self.swarm_proc = ManagedProcess([])
        self.rviz_proc = ManagedProcess([])
        self.tb_proc = ManagedProcess([])       # 터틀봇 goto 노드
        self.click_proc = ManagedProcess([])    # RViz 클릭→goal_pos 브리지

        self._set_window_icon()

        # 연결 상태 변화 감지(토스트/소리 알림)용
        self._prev_ready = {n: False for n in self.cf_names}

        tabs = QTabWidget()
        tabs.addTab(self._build_backend_tab(), '환경')
        tabs.addTab(self._build_connection_tab(), '연결')
        tabs.addTab(self._build_mode_tab(), '모드')
        tabs.addTab(self._build_control_tab(), '테스트/상태')
        tabs.addTab(self._build_settings_tab(), '설정')
        tabs.addTab(self._build_anchor_tab(), '앵커')
        tabs.addTab(self._build_turtlebot_tab(), '터틀봇')

        # 상단 토스트 배너 + 탭 (배너는 어느 탭에서도 보이도록 중앙 위젯 상단에)
        central = QWidget()
        cv = QVBoxLayout(central)
        cv.setContentsMargins(0, 0, 0, 0)
        self.banner = QLabel('')
        self.banner.setVisible(False)
        self.banner.setAlignment(Qt.AlignCenter)
        cv.addWidget(self.banner)
        cv.addWidget(tabs, 1)
        self.setCentralWidget(central)

        self._toast_timer = QTimer(self)
        self._toast_timer.setSingleShot(True)
        self._toast_timer.timeout.connect(lambda: self.banner.setVisible(False))

        # ROS→GUI 폴링
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(100)

        self._load_anchor_file()
        # GUI 시작 시 기본으로 RViz 표시(실기/추상 토픽 3D 뷰)
        self._rviz_start()

    # ==================================================================
    # 탭 0 — 환경(백엔드): 실기 / Gazebo / Isaac Sim
    # ==================================================================

    def _build_backend_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        gb = QGroupBox('실행 환경 선택')
        gl = QVBoxLayout(gb)
        self.backend_group = QButtonGroup(self)
        self.rb_real = QRadioButton('실 기체 — Crazyradio + Crazyflie 드라이버 (crazyflie.launch.py)')
        self.rb_gazebo = QRadioButton('시뮬: Gazebo — drone_gazebo_world (cf0~cf4 동역학 + 3D)')
        self.rb_isaac = QRadioButton('시뮬: Isaac Sim — load_scene (conda isaaclab 필요)')
        self.rb_real.setChecked(True)
        for rb in (self.rb_real, self.rb_gazebo, self.rb_isaac):
            self.backend_group.addButton(rb)
            gl.addWidget(rb)
        v.addWidget(gb)

        # 옵션
        opt = QHBoxLayout()
        self.real_swarm = QCheckBox('실기 군집(4기, _swarm params)')
        self.gz_headless = QCheckBox('Gazebo headless(GUI 없이)')
        opt.addWidget(self.real_swarm)
        opt.addWidget(self.gz_headless)
        opt.addStretch(1)
        v.addLayout(opt)

        # RViz 제어 (환경별 자동 전환)
        rv = QHBoxLayout()
        self.rviz_auto_hide = QCheckBox('시뮬(Gazebo/Isaac)에서 RViz 자동 숨김')
        self.rviz_auto_hide.setChecked(True)
        self.btn_rviz = QPushButton('RViz 열기/닫기')
        self.btn_rviz.clicked.connect(self._rviz_toggle)
        rv.addWidget(self.rviz_auto_hide)
        rv.addWidget(self.btn_rviz)
        rv.addStretch(1)
        v.addLayout(rv)

        # 시작/중지
        btn_row = QHBoxLayout()
        self.btn_backend_start = QPushButton('▶ 환경 시작')
        self.btn_backend_start.setStyleSheet('font-weight:bold; padding:8px;')
        self.btn_backend_start.clicked.connect(self._backend_start)
        self.btn_backend_stop = QPushButton('■ 환경 중지')
        self.btn_backend_stop.setStyleSheet('padding:8px;')
        self.btn_backend_stop.clicked.connect(self._backend_stop)
        btn_row.addWidget(self.btn_backend_start)
        btn_row.addWidget(self.btn_backend_stop)
        v.addLayout(btn_row)

        self.backend_status = QLabel('환경: 미실행')
        v.addWidget(self.backend_status)

        note = QLabel(
            '※ 실기/Gazebo 는 ros2 launch, Isaac 은 conda(isaaclab) 래퍼로 실행됩니다.\n'
            '※ Isaac 은 ~/miniforge3 isaaclab 환경과 ~/IsaacLab 클론이 있어야 합니다(없으면 로그에 오류).\n'
            '※ 어느 환경이든 /cfN/odom·takeoff·cmd_pos 토픽 인터페이스는 동일하여 모드/조종 탭이 그대로 동작합니다.')
        note.setStyleSheet('color:#888;')
        v.addWidget(note)

        # 데스크톱 아이콘 설치
        dt_row = QHBoxLayout()
        btn_desktop = QPushButton('🖥  데스크톱 아이콘 설치(다음부터 더블클릭 실행)')
        btn_desktop.clicked.connect(self._install_desktop)
        dt_row.addWidget(btn_desktop)
        dt_row.addStretch(1)
        v.addLayout(dt_row)

        v.addWidget(QLabel('환경 로그:'))
        self.backend_log = QPlainTextEdit()
        self.backend_log.setReadOnly(True)
        self.backend_log.setFont(QFont('Monospace', 9))
        v.addWidget(self.backend_log, 1)
        return w

    def _isaac_script(self):
        try:
            d = get_package_share_directory('q1_isaac_sim')
        except Exception:
            return None
        p = os.path.join(d, 'scripts', 'run_isaac_with_ros2.sh')
        return p if os.path.exists(p) else None

    def _backend_cmd(self):
        """선택 환경 → (실행 커맨드 리스트, 이름). 실행 불가 시 (None, 이름)."""
        if self.rb_real.isChecked():
            # GUI 실행 시에는 수동 연결(연결 탭의 "연결" 버튼)로 제어한다.
            cmd = ['ros2', 'launch', 'q1_crazyflie', 'crazyflie.launch.py',
                   'auto_connect:=false']
            if self.real_swarm.isChecked():
                cmd.append('params_file:=' + os.path.join(
                    _cf_config_dir(), 'crazyflie_params_swarm.yaml'))
            return cmd, '실기'
        if self.rb_gazebo.isChecked():
            cmd = ['ros2', 'launch', 'q1_uwb_sim', 'drone_gazebo_world.launch.py']
            if self.gz_headless.isChecked():
                cmd.append('headless:=true')
            return cmd, 'Gazebo'
        if self.rb_isaac.isChecked():
            sh = self._isaac_script()
            if sh is None:
                return None, 'Isaac Sim'
            return ['bash', sh, '-m', 'q1_isaac_sim.demos.load_scene'], 'Isaac Sim'
        return None, '?'

    def _backend_start(self):
        if self.backend_proc.is_running():
            QMessageBox.information(self, '환경', '이미 환경이 실행 중입니다. 먼저 중지하세요.')
            return
        cmd, name = self._backend_cmd()
        if cmd is None:
            QMessageBox.warning(
                self, '실행 불가',
                f'{name} 을 실행할 수 없습니다.\n'
                'Isaac: q1_isaac_sim 패키지/래퍼 스크립트를 찾을 수 없습니다.')
            return
        self.backend_proc = ManagedProcess(cmd)
        self.backend_proc.start()
        self.backend_log.appendPlainText(f'[{name}] 시작: {" ".join(cmd)}')
        self.backend_status.setText(f'환경: {name} 실행 중')
        self._toast(f'환경 시작: {name}', 'info')

        # RViz 환경별 자동 전환: 시뮬은 자체 3D 뷰가 있어 숨김, 실기는 표시
        is_sim = name in ('Gazebo', 'Isaac Sim')
        if self.rviz_auto_hide.isChecked() and is_sim:
            self._rviz_stop()
        elif not is_sim:
            self._rviz_start()

    def _backend_stop(self):
        if self.backend_proc.is_running():
            self.backend_proc.stop()
            self.backend_log.appendPlainText('[환경] 중지 요청')
        self.backend_status.setText('환경: 미실행')
        self._toast('환경 중지', 'info')

    # ------------------------------------------------------------------
    # RViz (GUI 가 직접 관리 — 환경별 자동 표시/숨김)
    # ------------------------------------------------------------------

    def _rviz_cmd(self):
        cfg = os.path.join(_gui_config_dir(), 'mission_control.rviz')
        return ['rviz2', '-d', cfg]

    def _rviz_start(self):
        if self.rviz_proc.is_running():
            return
        self.rviz_proc = ManagedProcess(self._rviz_cmd())
        self.rviz_proc.start()

    def _rviz_stop(self):
        if self.rviz_proc.is_running():
            self.rviz_proc.stop()

    def _rviz_toggle(self):
        if self.rviz_proc.is_running():
            self._rviz_stop()
            self._toast('RViz 닫음', 'info')
        else:
            self._rviz_start()
            self._toast('RViz 열음', 'info')

    # ------------------------------------------------------------------
    # 토스트 배너 + 소리 알림
    # ------------------------------------------------------------------

    _TOAST_STYLE = {
        'info': 'background:#2c3e50; color:white;',
        'ok': 'background:#27ae60; color:white;',
        'warn': 'background:#e67e22; color:white;',
        'error': 'background:#c0392b; color:white;',
    }

    def _busy_call(self, fn):
        """블로킹 서비스/파라미터 호출 동안 대기 커서 표시(GUI 멈춤처럼 보이지 않게)."""
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            return fn()
        finally:
            QApplication.restoreOverrideCursor()

    def _toast(self, text, level='info', beep=False):
        self.banner.setText(f'  {text}  ')
        self.banner.setStyleSheet(
            self._TOAST_STYLE.get(level, self._TOAST_STYLE['info'])
            + ' font-weight:bold; padding:6px;')
        self.banner.setVisible(True)
        self._toast_timer.start(4000)
        if beep:
            try:
                QApplication.beep()
            except Exception:
                pass

    # ------------------------------------------------------------------
    # 데스크톱 아이콘(런처) 설치
    # ------------------------------------------------------------------

    def _set_window_icon(self):
        try:
            icon = _gui_icon_path()
            if os.path.exists(icon):
                self.setWindowIcon(QIcon(icon))
        except Exception:
            pass

    @staticmethod
    def _find_ros_setup():
        for cand in sorted(glob.glob('/opt/ros/*/setup.bash'), reverse=True):
            if os.path.exists(cand):
                return cand
        return None

    @staticmethod
    def _find_ws_setup():
        """q1_gui 설치 prefix 로부터 워크스페이스 setup.bash 추정."""
        prefix = get_package_prefix('q1_gui')         # merged: <ws>/install
        for cand in (os.path.join(prefix, 'setup.bash'),
                     os.path.join(os.path.dirname(prefix), 'setup.bash')):
            if os.path.exists(cand):
                return cand
        return None

    def _install_desktop(self):
        """~/.local 에 런처 스크립트 + .desktop + 아이콘을 설치한다.

        symlink-install 여부와 무관하게 동작하도록, 절대 경로로 sourcing 하는
        개인 런처 스크립트(~/.local/bin/q1_mission_control)를 생성한다.
        """
        home = os.path.expanduser('~')
        ros_setup = self._find_ros_setup()
        ws_setup = self._find_ws_setup()
        if not ros_setup or not ws_setup:
            QMessageBox.warning(
                self, '설치 실패',
                f'환경 설정 파일을 찾지 못했습니다.\nROS: {ros_setup}\nWS: {ws_setup}')
            return

        bin_dir = os.path.join(home, '.local', 'bin')
        app_dir = os.path.join(home, '.local', 'share', 'applications')
        icon_dir = os.path.join(home, '.local', 'share', 'icons')
        for d in (bin_dir, app_dir, icon_dir):
            os.makedirs(d, exist_ok=True)

        launcher = os.path.join(bin_dir, 'q1_mission_control')
        with open(launcher, 'w', encoding='utf-8') as f:
            f.write(
                '#!/usr/bin/env bash\n'
                '# Q1 Mission Control 런처 (자동 생성). 더블클릭/아이콘 실행용.\n'
                f'source "{ros_setup}"\n'
                f'source "{ws_setup}"\n'
                'exec ros2 launch q1_gui mission_control.launch.py "$@"\n')
        os.chmod(launcher, 0o755)

        # 아이콘 복사
        icon_dst = os.path.join(icon_dir, 'q1_mission_control.svg')
        try:
            src = _gui_icon_path()
            if os.path.exists(src):
                import shutil
                shutil.copyfile(src, icon_dst)
            else:
                icon_dst = 'utilities-terminal'
        except Exception:
            icon_dst = 'utilities-terminal'

        desktop_text = (
            '[Desktop Entry]\n'
            'Type=Application\n'
            'Version=1.0\n'
            'Name=Q1 Mission Control\n'
            'Name[ko]=Q1 미션 컨트롤\n'
            'Comment=UWB 드론/군집 통합 운용 (실기/Gazebo/Isaac)\n'
            f'Exec={launcher}\n'
            f'Icon={icon_dst}\n'
            'Terminal=false\n'
            'Categories=Science;Utility;\n')

        desktop_app = os.path.join(app_dir, 'q1_mission_control.desktop')
        with open(desktop_app, 'w', encoding='utf-8') as f:
            f.write(desktop_text)
        os.chmod(desktop_app, 0o755)

        # 바탕화면에도 복사(있으면) + 실행 가능/신뢰 표시
        desktop_dir = os.path.join(home, 'Desktop')
        desktop_copy = None
        if os.path.isdir(desktop_dir):
            desktop_copy = os.path.join(desktop_dir, 'q1_mission_control.desktop')
            with open(desktop_copy, 'w', encoding='utf-8') as f:
                f.write(desktop_text)
            os.chmod(desktop_copy, 0o755)
            os.system(f'gio set "{desktop_copy}" metadata::trusted true >/dev/null 2>&1')

        os.system(f'update-desktop-database "{app_dir}" >/dev/null 2>&1')

        msg = ('설치 완료 — 앱 메뉴에서 "Q1 Mission Control" 검색해 실행하세요.\n\n'
               f'런처: {launcher}\n앱 항목: {desktop_app}')
        if desktop_copy:
            msg += f'\n바탕화면: {desktop_copy} (우클릭 → 실행 허용 필요할 수 있음)'
        QMessageBox.information(self, '데스크톱 아이콘 설치', msg)

    # ==================================================================
    # 탭 0.5 — 연결 (실기 라디오 설정 + 연결/해제)
    # ==================================================================

    DRIVER_NODE = 'crazyflie_driver'
    DATARATES = ['250K', '1M', '2M']

    def _build_connection_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        v.addWidget(QLabel('<b>실기 라디오 설정</b> — 채널/데이터레이트/주소를 확인·변경한 뒤 '
                           '"라디오 설정 적용" → "연결".'))

        # 라디오 테이블: 드론 / 채널 / 레이트 / 주소(hex) / 상태
        self.conn_table = QTableWidget(len(self.cf_names), 5)
        self.conn_table.setHorizontalHeaderLabels(
            ['드론', '채널(0-125)', '데이터레이트', '주소(hex)', '상태'])
        self.conn_table.verticalHeader().setVisible(False)
        self.conn_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.conn_rate_combos = {}
        for r, n in enumerate(self.cf_names):
            self.conn_table.setItem(r, 0, QTableWidgetItem(n))
            self.conn_table.setItem(r, 1, QTableWidgetItem('80'))
            combo = QComboBox()
            combo.addItems(self.DATARATES)
            combo.setCurrentText('2M')
            self.conn_rate_combos[r] = combo
            self.conn_table.setCellWidget(r, 2, combo)
            self.conn_table.setItem(r, 3, QTableWidgetItem(f'E7E7E7E70{r + 1}'))
            st = QTableWidgetItem('○ 미연결')
            self.conn_table.setItem(r, 4, st)
        v.addWidget(self.conn_table)

        row = QHBoxLayout()
        btn_load = QPushButton('현재값 불러오기')
        btn_load.clicked.connect(self._conn_load)
        btn_apply = QPushButton('라디오 설정 적용')
        btn_apply.clicked.connect(self._conn_apply_uris)
        row.addWidget(btn_load)
        row.addWidget(btn_apply)
        row.addStretch(1)
        v.addLayout(row)

        btn_row = QHBoxLayout()
        self.btn_connect = QPushButton('🔌  연결')
        self.btn_connect.setStyleSheet(
            'background:#27ae60; color:white; font-weight:bold; padding:12px; font-size:14px;')
        self.btn_connect.clicked.connect(self._conn_connect)
        self.btn_disconnect = QPushButton('연결 해제')
        self.btn_disconnect.setStyleSheet('padding:12px;')
        self.btn_disconnect.clicked.connect(self._conn_disconnect)
        btn_row.addWidget(self.btn_connect, 2)
        btn_row.addWidget(self.btn_disconnect, 1)
        v.addLayout(btn_row)

        self.conn_status = QLabel('상태: 대기')
        v.addWidget(self.conn_status)

        note = QLabel(
            '※ "환경 → 실기 → 환경 시작"으로 드라이버를 먼저 띄우세요(GUI 실행 시 자동연결 꺼짐).\n'
            '※ URI = radio://0/<채널>/<레이트>/<주소>. 라디오 변경은 연결 해제 상태에서만 적용됩니다.\n'
            '※ 연결되면 상태 열이 ● 준비로 바뀌고, 기체 정보 탭에 자이로/배터리/라디오가 표시됩니다.')
        note.setStyleSheet('color:#888;')
        v.addWidget(note)
        v.addStretch(1)
        return w

    def _conn_build_uris(self):
        """테이블 → URI 리스트. 오류 시 (None, 메시지)."""
        uris = []
        for r in range(self.conn_table.rowCount()):
            try:
                ch = int(self.conn_table.item(r, 1).text().strip())
                if not (0 <= ch <= 125):
                    return None, f'{r + 1}행 채널은 0~125 여야 합니다.'
                rate = self.conn_rate_combos[r].currentText()
                addr = self.conn_table.item(r, 3).text().strip()
                if not addr:
                    return None, f'{r + 1}행 주소가 비었습니다.'
            except (AttributeError, ValueError):
                return None, f'{r + 1}행 값이 올바르지 않습니다.'
            uris.append(f'radio://0/{ch}/{rate}/{addr}')
        return uris, None

    def _conn_apply_uris(self):
        uris, err = self._conn_build_uris()
        if uris is None:
            QMessageBox.warning(self, '라디오 설정 오류', err)
            return
        ok, msg = self._busy_call(
            lambda: self.link.set_remote_params(self.DRIVER_NODE, {'uris': uris}))
        if ok:
            self.conn_status.setText(f'라디오 적용됨: {uris}')
            QMessageBox.information(self, '라디오 설정', '적용 완료\n' + '\n'.join(uris))
        else:
            QMessageBox.warning(self, '라디오 설정 실패', msg)

    def _conn_load(self):
        vals = self._busy_call(
            lambda: self.link.get_remote_params(self.DRIVER_NODE, ['uris']))
        if not vals or not vals.get('uris'):
            QMessageBox.information(
                self, '불러오기', '드라이버에서 uris 를 읽지 못했습니다(실행 중인지 확인).')
            return
        uris = vals['uris']
        import re
        pat = re.compile(r'radio://(\d+)/(\d+)/(\w+)/(\w+)')
        for r, uri in enumerate(uris):
            if r >= self.conn_table.rowCount():
                break
            m = pat.match(uri)
            if not m:
                continue
            _dev, ch, rate, addr = m.groups()
            self.conn_table.item(r, 1).setText(ch)
            if rate in self.DATARATES:
                self.conn_rate_combos[r].setCurrentText(rate)
            self.conn_table.item(r, 3).setText(addr)
        self.conn_status.setText(f'현재값 불러옴: {uris}')

    def _conn_connect(self):
        ok, msg = self._busy_call(
            lambda: self.link.call_trigger(f'/{self.DRIVER_NODE}/connect'))
        self.conn_status.setText(('연결: ' if ok else '연결 실패: ') + msg)
        if ok:
            self._toast(f'연결 시도: {msg}', 'info', beep=True)
        else:
            self._toast(f'연결 실패: {msg}', 'error', beep=True)
            QMessageBox.warning(self, '연결 실패', msg)

    def _conn_disconnect(self):
        ok, msg = self._busy_call(
            lambda: self.link.call_trigger(f'/{self.DRIVER_NODE}/disconnect'))
        self.conn_status.setText(('연결 해제: ' if ok else '실패: ') + msg)
        self._toast('연결 해제' if ok else f'해제 실패: {msg}',
                    'info' if ok else 'error', beep=True)

    # ==================================================================
    # 탭 1 — 모드
    # ==================================================================

    def _build_mode_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        gb = QGroupBox('비행 모드 선택')
        gl = QVBoxLayout(gb)
        self.mode_group = QButtonGroup(self)
        self.rb_hover = QRadioButton('호버링 모드 — 선택 드론 이륙 후 제자리 호버')
        self.rb_follow = QRadioButton('팔로우 모드 — 사람 태그 추종 (drone_follow_me)')
        self.rb_swarm = QRadioButton('군집비행 모드 — 4기 호버→전후진 데모 (swarm_hover_demo)')
        self.rb_hover.setChecked(True)
        for rb in (self.rb_hover, self.rb_follow, self.rb_swarm):
            self.mode_group.addButton(rb)
            gl.addWidget(rb)
        v.addWidget(gb)

        # 대상 드론 (호버용)
        row = QHBoxLayout()
        row.addWidget(QLabel('대상 드론(호버):'))
        self.mode_drone = QComboBox()
        self.mode_drone.addItem('전체')
        for n in self.cf_names:
            self.mode_drone.addItem(n)
        row.addWidget(self.mode_drone)
        row.addWidget(QLabel('이륙 고도(m):'))
        self.mode_height = QDoubleSpinBox()
        self.mode_height.setRange(0.1, 2.0)
        self.mode_height.setSingleStep(0.1)
        self.mode_height.setValue(0.5)
        row.addWidget(self.mode_height)
        row.addStretch(1)
        v.addLayout(row)

        # 모드별 세부 파라미터 (실행 시 -p 오버라이드로 전달)
        self.follow_group = QGroupBox('팔로우 파라미터')
        fg = QFormLayout(self.follow_group)
        self.p_follow_distance = QDoubleSpinBox()
        self.p_follow_distance.setRange(0.2, 5.0); self.p_follow_distance.setSingleStep(0.1)
        self.p_follow_distance.setValue(0.5)
        self.p_follow_altitude = QDoubleSpinBox()
        self.p_follow_altitude.setRange(0.1, 2.0); self.p_follow_altitude.setSingleStep(0.1)
        self.p_follow_altitude.setValue(0.5)
        self.p_target_tag = QLineEdit('1E52')
        fg.addRow('follow_distance(m)', self.p_follow_distance)
        fg.addRow('follow_altitude(m)', self.p_follow_altitude)
        fg.addRow('target_tag_id', self.p_target_tag)
        v.addWidget(self.follow_group)

        self.swarm_group = QGroupBox('군집 파라미터 (takeoff_height 는 위 이륙 고도 사용)')
        sg = QFormLayout(self.swarm_group)
        self.p_move_distance = QDoubleSpinBox()
        self.p_move_distance.setRange(0.0, 2.0); self.p_move_distance.setSingleStep(0.1)
        self.p_move_distance.setValue(0.3)
        self.p_move_settle = QDoubleSpinBox()
        self.p_move_settle.setRange(0.5, 10.0); self.p_move_settle.setSingleStep(0.5)
        self.p_move_settle.setValue(2.5)
        self.p_cycles = QSpinBox(); self.p_cycles.setRange(1, 20); self.p_cycles.setValue(1)
        self.p_auto_land = QCheckBox(); self.p_auto_land.setChecked(False)
        sg.addRow('move_distance(m)', self.p_move_distance)
        sg.addRow('move_settle(s)', self.p_move_settle)
        sg.addRow('cycles', self.p_cycles)
        sg.addRow('auto_land', self.p_auto_land)
        v.addWidget(self.swarm_group)

        for rb in (self.rb_hover, self.rb_follow, self.rb_swarm):
            rb.toggled.connect(self._update_mode_params_visibility)

        # 실행/중지
        btn_row = QHBoxLayout()
        self.btn_mode_run = QPushButton('▶ 실행')
        self.btn_mode_run.setStyleSheet('font-weight:bold; padding:8px;')
        self.btn_mode_run.clicked.connect(self._mode_run)
        self.btn_mode_stop = QPushButton('■ 중지')
        self.btn_mode_stop.setStyleSheet('padding:8px;')
        self.btn_mode_stop.clicked.connect(self._mode_stop)
        btn_row.addWidget(self.btn_mode_run)
        btn_row.addWidget(self.btn_mode_stop)
        v.addLayout(btn_row)

        note = QLabel(
            '※ 드라이버(crazyflie_driver)는 외부 터미널에서 먼저 띄우세요.\n'
            '   팔로우는 q1/tags(serial_listener)·tag_extpos 도 외부에서 필요합니다.')
        note.setStyleSheet('color:#888;')
        v.addWidget(note)

        # ready 인디케이터
        self.ready_label = QLabel('드라이버 ready: -')
        v.addWidget(self.ready_label)

        # 로그
        v.addWidget(QLabel('실행 로그:'))
        self.mode_log = QPlainTextEdit()
        self.mode_log.setReadOnly(True)
        self.mode_log.setFont(QFont('Monospace', 9))
        v.addWidget(self.mode_log, 1)

        self._update_mode_params_visibility()
        return w

    def _update_mode_params_visibility(self):
        self.follow_group.setVisible(self.rb_follow.isChecked())
        self.swarm_group.setVisible(self.rb_swarm.isChecked())

    def _mode_run(self):
        if self.rb_hover.isChecked():
            targets = self._selected_mode_drones()
            h = self.mode_height.value()
            for n in targets:
                self.link.takeoff(n, h)
            self.mode_log.appendPlainText(
                f'[호버] 이륙 발행 → {targets} @ {h:.2f}m')
        elif self.rb_follow.isChecked():
            if self.follow_proc.is_running():
                self.mode_log.appendPlainText('[팔로우] 이미 실행 중')
                return
            params = os.path.join(_cf_config_dir(), 'drone_follow_me_params.yaml')
            # 파라미터 파일 위에 GUI 값으로 -p 오버라이드. target_tag_id 는 숫자처럼
            # 보일 수 있어(예: 1E52→1e52) 작은따옴표로 감싸 문자열로 강제.
            self.follow_proc = ManagedProcess(
                ['ros2', 'run', 'q1_crazyflie', 'drone_follow_me',
                 '--ros-args', '--params-file', params,
                 '-p', f'follow_distance:={self.p_follow_distance.value()}',
                 '-p', f'follow_altitude:={self.p_follow_altitude.value()}',
                 '-p', f"target_tag_id:='{self.p_target_tag.text().strip()}'"])
            self.follow_proc.start()
            self.mode_log.appendPlainText(
                f'[팔로우] drone_follow_me 실행 (dist={self.p_follow_distance.value()}, '
                f'alt={self.p_follow_altitude.value()}, tag={self.p_target_tag.text().strip()})')
        elif self.rb_swarm.isChecked():
            if self.swarm_proc.is_running():
                self.mode_log.appendPlainText('[군집] 이미 실행 중')
                return
            self.swarm_proc = ManagedProcess(
                ['ros2', 'run', 'q1_crazyflie', 'swarm_hover_demo',
                 '--ros-args',
                 '-p', f'cf_names:=[{",".join(self.cf_names)}]',
                 '-p', f'takeoff_height:={self.mode_height.value()}',
                 '-p', f'move_distance:={self.p_move_distance.value()}',
                 '-p', f'move_settle:={self.p_move_settle.value()}',
                 '-p', f'cycles:={self.p_cycles.value()}',
                 '-p', f'auto_land:={"true" if self.p_auto_land.isChecked() else "false"}'])
            self.swarm_proc.start()
            self.mode_log.appendPlainText('[군집] swarm_hover_demo 실행')

    def _mode_stop(self):
        if self.follow_proc.is_running():
            self.follow_proc.stop()
            self.mode_log.appendPlainText('[팔로우] 중지')
        if self.swarm_proc.is_running():
            self.swarm_proc.stop()
            self.mode_log.appendPlainText('[군집] 중지')
        # 안전: 선택 드론(또는 전체) 착륙
        for n in self._selected_mode_drones():
            self.link.land(n)
        self.mode_log.appendPlainText('[중지] 착륙 명령 발행')

    def _selected_mode_drones(self):
        sel = self.mode_drone.currentText()
        return list(self.cf_names) if sel == '전체' else [sel]

    # ==================================================================
    # 탭 2 — 테스트/상태
    # ==================================================================

    def _build_control_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        # 상태 테이블
        self.status_table = QTableWidget(len(self.cf_names), 7)
        self.status_table.setHorizontalHeaderLabels(
            ['드론', 'ready', 'battery(V)', 'x', 'y', 'z', 'follow_status'])
        self.status_table.verticalHeader().setVisible(False)
        self.status_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.Stretch)
        for r, n in enumerate(self.cf_names):
            self.status_table.setItem(r, 0, QTableWidgetItem(n))
            for c in range(1, 7):
                self.status_table.setItem(r, c, QTableWidgetItem('-'))
        v.addWidget(self.status_table)

        # 기체 정보 (cfclient 풍, 선택 드론) — 자이로/배터리/라디오/자세
        info_box = QGroupBox('기체 정보 (선택 드론)')
        ig = QGridLayout(info_box)
        self.info = {}

        def info_row(r, key, label):
            ig.addWidget(QLabel(f'<b>{label}</b>'), r, 0)
            lbl = QLabel('-')
            self.info[key] = lbl
            ig.addWidget(lbl, r, 1)

        info_row(0, 'sel', '드론')
        info_row(1, 'battery', '배터리')
        info_row(2, 'radio', '라디오')
        info_row(3, 'gyro', '자이로(°/s)')
        info_row(4, 'attitude', '자세(°)')
        info_row(5, 'accel', '가속도(m/s²)')
        info_row(6, 'pos', '위치(m)')
        info_row(7, 'vel', '속도(m/s)')
        ig.setColumnStretch(1, 1)
        v.addWidget(info_box)

        # 수동 조종
        ctl = QGroupBox('수동 조종 (테스트 모드)')
        cg = QVBoxLayout(ctl)

        row = QHBoxLayout()
        row.addWidget(QLabel('대상:'))
        self.ctl_drone = QComboBox()
        self.ctl_drone.addItem('전체')
        for n in self.cf_names:
            self.ctl_drone.addItem(n)
        row.addWidget(self.ctl_drone)
        row.addWidget(QLabel('이륙 고도(m):'))
        self.ctl_height = QDoubleSpinBox()
        self.ctl_height.setRange(0.1, 2.0)
        self.ctl_height.setSingleStep(0.1)
        self.ctl_height.setValue(0.5)
        row.addWidget(self.ctl_height)
        btn_to = QPushButton('이륙')
        btn_to.clicked.connect(self._ctl_takeoff)
        btn_ld = QPushButton('착륙')
        btn_ld.clicked.connect(self._ctl_land)
        row.addWidget(btn_to)
        row.addWidget(btn_ld)
        row.addStretch(1)
        cg.addLayout(row)

        # Jog 패드 (cmd_rel)
        jrow = QHBoxLayout()
        jrow.addWidget(QLabel('스텝(m):'))
        self.jog_step = QDoubleSpinBox()
        self.jog_step.setRange(0.05, 1.0)
        self.jog_step.setSingleStep(0.05)
        self.jog_step.setValue(0.2)
        jrow.addWidget(self.jog_step)
        jrow.addStretch(1)
        cg.addLayout(jrow)

        grid = QGridLayout()
        # 십자 배치: +X 앞 / -X 뒤 / +Y 좌 / -Y 우 / +Z 상승 / -Z 하강
        self._add_jog(grid, '▲ +X', 0, 1, dx=1)
        self._add_jog(grid, '◀ +Y', 1, 0, dy=1)
        self._add_jog(grid, '▶ -Y', 1, 2, dy=-1)
        self._add_jog(grid, '▼ -X', 2, 1, dx=-1)
        self._add_jog(grid, '⤴ +Z', 0, 3, dz=1)
        self._add_jog(grid, '⤵ -Z', 2, 3, dz=-1)
        cg.addLayout(grid)

        # 절대 goto
        gorow = QHBoxLayout()
        gorow.addWidget(QLabel('goto x,y,z:'))
        self.goto_x = QDoubleSpinBox(); self.goto_x.setRange(-10, 10); self.goto_x.setSingleStep(0.1)
        self.goto_y = QDoubleSpinBox(); self.goto_y.setRange(-10, 10); self.goto_y.setSingleStep(0.1)
        self.goto_z = QDoubleSpinBox(); self.goto_z.setRange(0.1, 2.0); self.goto_z.setSingleStep(0.1); self.goto_z.setValue(0.5)
        for s in (self.goto_x, self.goto_y, self.goto_z):
            gorow.addWidget(s)
        btn_go = QPushButton('이동(cmd_pos)')
        btn_go.clicked.connect(self._ctl_goto)
        gorow.addWidget(btn_go)
        gorow.addStretch(1)
        cg.addLayout(gorow)

        v.addWidget(ctl)

        # 키보드 조종
        self.kb_check = QCheckBox(
            '키보드 조종 활성화 — W/S=앞뒤(±X), A/D=좌우(±Y), R/F=상하(±Z), '
            'T=이륙, Space=착륙, Esc=비상정지')
        self.kb_check.toggled.connect(self._on_kb_toggle)
        v.addWidget(self.kb_check)

        # 비상정지
        self.btn_estop = QPushButton('■ 비상 정지 (EMERGENCY STOP)')
        self.btn_estop.setStyleSheet(
            'background:#c0392b; color:white; font-weight:bold; padding:14px; font-size:14px;')
        self.btn_estop.clicked.connect(self._estop)
        v.addWidget(self.btn_estop)

        return w

    def _add_jog(self, grid, label, r, c, dx=0, dy=0, dz=0):
        b = QPushButton(label)
        b.setMinimumHeight(36)
        b.clicked.connect(lambda: self._jog(dx, dy, dz))
        grid.addWidget(b, r, c)

    def _selected_ctl_drones(self):
        sel = self.ctl_drone.currentText()
        return list(self.cf_names) if sel == '전체' else [sel]

    def _ctl_takeoff(self):
        for n in self._selected_ctl_drones():
            self.link.takeoff(n, self.ctl_height.value())

    def _ctl_land(self):
        for n in self._selected_ctl_drones():
            self.link.land(n)

    def _jog(self, dx, dy, dz):
        s = self.jog_step.value()
        for n in self._selected_ctl_drones():
            self.link.cmd_rel(n, dx * s, dy * s, dz * s)

    def _ctl_goto(self):
        for n in self._selected_ctl_drones():
            self.link.cmd_pos(n, self.goto_x.value(), self.goto_y.value(),
                              self.goto_z.value())

    def _estop(self):
        self.link.estop()
        self.mode_log.appendPlainText('[!] 비상 정지 발행')
        self._toast('비상 정지 발행!', 'error', beep=True)

    # --- 키보드 조종 ---

    def _on_kb_toggle(self, on):
        if on:
            # 키 이벤트가 윈도우로 오도록 포커스 확보
            self.setFocus()
            self.statusBar().showMessage(
                '키보드 조종 ON — 창에 포커스를 두고 W/A/S/D/R/F/T/Space/Esc 사용', 5000)

    def keyPressEvent(self, e):
        if not self.kb_check.isChecked():
            return super().keyPressEvent(e)
        k = e.key()
        if k == Qt.Key_W:
            self._jog(1, 0, 0)
        elif k == Qt.Key_S:
            self._jog(-1, 0, 0)
        elif k == Qt.Key_A:
            self._jog(0, 1, 0)
        elif k == Qt.Key_D:
            self._jog(0, -1, 0)
        elif k == Qt.Key_R:
            self._jog(0, 0, 1)
        elif k == Qt.Key_F:
            self._jog(0, 0, -1)
        elif k == Qt.Key_T:
            self._ctl_takeoff()
        elif k == Qt.Key_Space:
            self._ctl_land()
        elif k == Qt.Key_Escape:
            self._estop()
        else:
            return super().keyPressEvent(e)

    # ==================================================================
    # 탭 3 — 설정
    # ==================================================================

    def _build_settings_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        row = QHBoxLayout()
        row.addWidget(QLabel('설정 파일:'))
        self.settings_file = QComboBox()
        for label in SETTINGS_FILES:
            self.settings_file.addItem(label)
        self.settings_file.currentIndexChanged.connect(self._settings_load)
        row.addWidget(self.settings_file, 1)
        btn_reload = QPushButton('불러오기')
        btn_reload.clicked.connect(self._settings_load)
        btn_save = QPushButton('저장(yaml)')
        btn_save.clicked.connect(self._settings_save)
        btn_apply = QPushButton('런타임 적용')
        btn_apply.setStyleSheet('font-weight:bold;')
        btn_apply.clicked.connect(self._settings_apply_runtime)
        row.addWidget(btn_reload)
        row.addWidget(btn_save)
        row.addWidget(btn_apply)
        v.addLayout(row)

        self.settings_form_host = QWidget()
        self.settings_form = QFormLayout(self.settings_form_host)
        v.addWidget(self.settings_form_host, 1)

        note = QLabel(
            '※ 저장(yaml): 설치본(install/share) yaml 편집(주석 보존). symlink-install 이면 소스도 갱신.\n'
            '※ 런타임 적용: 실행 중인 노드에 즉시 반영(SetParameters). uris·cf_names·update_rate '
            '등 구조적 항목은 재기동 필요.')
        note.setStyleSheet('color:#888;')
        v.addWidget(note)

        self._settings_rows = {}   # key -> (widget, original_value)
        self._settings_load()
        return w

    def _current_settings_path(self):
        fname, _node = SETTINGS_FILES[self.settings_file.currentText()]
        return os.path.join(_cf_config_dir(), fname)

    def _current_settings_node(self):
        _fname, node = SETTINGS_FILES[self.settings_file.currentText()]
        return node

    def _collect_settings_updates(self):
        """편집 폼 → {key: typed_value}. 값 오류 시 (None, key) 반환."""
        updates = {}
        for key, (widget, original) in self._settings_rows.items():
            try:
                updates[key] = self._read_setting_widget(widget, original)
            except ValueError:
                return None, key
        return updates, None

    def _settings_load(self):
        # 폼 비우기
        while self.settings_form.rowCount():
            self.settings_form.removeRow(0)
        self._settings_rows = {}

        path = self._current_settings_path()
        try:
            params = settings_io.load_params(path)
        except Exception as e:
            QMessageBox.warning(self, '불러오기 실패', f'{path}\n{e}')
            return

        for key, val in params.items():
            # 문자열 리스트(uris, cf_names 등 블록 리스트)는 편집 제외
            if isinstance(val, list) and any(isinstance(x, str) for x in val):
                continue
            widget = self._make_setting_widget(val)
            self._settings_rows[key] = (widget, val)
            self.settings_form.addRow(QLabel(key), widget)

    def _make_setting_widget(self, val):
        if isinstance(val, bool):
            cb = QCheckBox()
            cb.setChecked(val)
            return cb
        # 숫자 리스트 / 스칼라 / 문자열 → 텍스트
        le = QLineEdit()
        if isinstance(val, list):
            le.setText(', '.join(str(x) for x in val))
        else:
            le.setText(str(val))
        return le

    def _settings_save(self):
        updates, bad = self._collect_settings_updates()
        if updates is None:
            QMessageBox.warning(self, '값 오류', f'{bad}: 값 형식을 확인하세요.')
            return
        path = self._current_settings_path()
        try:
            done = settings_io.update_param_lines(path, updates)
        except Exception as e:
            QMessageBox.warning(self, '저장 실패', f'{path}\n{e}')
            return
        missing = set(updates) - done
        msg = f'저장 완료: {path}\n갱신 {len(done)}개'
        if missing:
            msg += f'\n(파일에서 못 찾아 건너뜀: {sorted(missing)})'
        QMessageBox.information(self, '저장', msg)

    def _settings_apply_runtime(self):
        updates, bad = self._collect_settings_updates()
        if updates is None:
            QMessageBox.warning(self, '값 오류', f'{bad}: 값 형식을 확인하세요.')
            return
        node = self._current_settings_node()
        ok, msg = self._busy_call(lambda: self.link.set_remote_params(node, updates))
        if ok:
            QMessageBox.information(self, '런타임 적용', f'/{node} ← {msg}')
            self.statusBar().showMessage(f'/{node} 런타임 적용: {msg}', 4000)
        else:
            QMessageBox.warning(self, '런타임 적용 실패', f'/{node}\n{msg}')

    def _read_setting_widget(self, widget, original):
        if isinstance(widget, QCheckBox):
            return widget.isChecked()
        text = widget.text().strip()
        if isinstance(original, list):
            parts = [p.strip() for p in text.split(',') if p.strip() != '']
            return [self._num(p) for p in parts]
        if isinstance(original, bool):
            return text.lower() in ('true', '1', 'yes')
        if isinstance(original, int):
            return int(float(text))
        if isinstance(original, float):
            return float(text)
        return text   # str

    @staticmethod
    def _num(s):
        f = float(s)
        return int(f) if f.is_integer() and '.' not in s else f

    # ==================================================================
    # 탭 4 — 앵커
    # ==================================================================

    def _build_anchor_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        self.anchor_table = QTableWidget(4, 4)
        self.anchor_table.setHorizontalHeaderLabels(['id', 'x(m)', 'y(m)', 'z(m)'])
        self.anchor_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        v.addWidget(self.anchor_table)

        row = QHBoxLayout()
        for label, fn in [('발행(RViz 표시)', self._anchor_publish),
                          ('저장', self._anchor_save),
                          ('불러오기', self._load_anchor_file),
                          ('라이브 채우기(q1/anchors)', self._anchor_from_live)]:
            b = QPushButton(label)
            b.clicked.connect(fn)
            row.addWidget(b)
        v.addLayout(row)

        note = QLabel(
            '※ center-origin 좌표(박스 중앙=0,0). 4 앵커의 min/max 로 비행 박스 외곽선을 그립니다.\n'
            '※ 발행 → q1/anchors(latched) + /q1/anchors/markers. RViz 에 앵커·박스가 표시됩니다.')
        note.setStyleSheet('color:#888;')
        v.addWidget(note)
        v.addStretch(1)
        return w

    def _anchor_file_path(self):
        return os.path.join(_gui_config_dir(), 'anchors.yaml')

    def _load_anchor_file(self):
        path = self._anchor_file_path()
        anchors = []
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            anchors = data.get('anchors', [])
        except Exception:
            anchors = []
        if not anchors:
            anchors = [
                {'id': 'DC08', 'x': -3.22, 'y': -3.145, 'z': 0.0},
                {'id': '109F', 'x': 3.22, 'y': -3.145, 'z': 0.0},
                {'id': '4B24', 'x': -3.22, 'y': 3.145, 'z': 0.0},
                {'id': '568C', 'x': 3.22, 'y': 3.145, 'z': 0.0},
            ]
        self._fill_anchor_table(anchors)

    def _fill_anchor_table(self, anchors):
        self.anchor_table.setRowCount(len(anchors))
        for r, a in enumerate(anchors):
            self.anchor_table.setItem(r, 0, QTableWidgetItem(str(a.get('id', ''))))
            self.anchor_table.setItem(r, 1, QTableWidgetItem(str(a.get('x', 0.0))))
            self.anchor_table.setItem(r, 2, QTableWidgetItem(str(a.get('y', 0.0))))
            self.anchor_table.setItem(r, 3, QTableWidgetItem(str(a.get('z', 0.0))))

    def _read_anchor_table(self):
        anchors = []
        for r in range(self.anchor_table.rowCount()):
            try:
                aid = self.anchor_table.item(r, 0).text().strip()
                x = float(self.anchor_table.item(r, 1).text())
                y = float(self.anchor_table.item(r, 2).text())
                z = float(self.anchor_table.item(r, 3).text())
            except (AttributeError, ValueError):
                raise ValueError(f'{r+1}행 값이 올바르지 않습니다.')
            anchors.append({'id': aid, 'x': x, 'y': y, 'z': z})
        return anchors

    def _anchor_publish(self):
        try:
            anchors = self._read_anchor_table()
        except ValueError as e:
            QMessageBox.warning(self, '앵커 오류', str(e))
            return
        self.link.publish_anchors(anchors)
        self.statusBar().showMessage(f'앵커 {len(anchors)}개 발행 + 마커 게시', 3000)

    def _anchor_save(self):
        try:
            anchors = self._read_anchor_table()
        except ValueError as e:
            QMessageBox.warning(self, '앵커 오류', str(e))
            return
        path = self._anchor_file_path()
        try:
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump({'anchors': anchors}, f, allow_unicode=True,
                               sort_keys=False)
        except Exception as e:
            QMessageBox.warning(self, '저장 실패', f'{path}\n{e}')
            return
        QMessageBox.information(self, '저장', f'저장 완료: {path}')

    def _anchor_from_live(self):
        anchors = self.link.take_live_anchors()
        if not anchors:
            QMessageBox.information(
                self, '라이브 앵커 없음',
                'q1/anchors 토픽에서 받은 앵커가 없습니다.\n'
                'gateway(serial_listener)가 앵커를 발행 중인지 확인하세요.')
            return
        self._fill_anchor_table(anchors)
        self.statusBar().showMessage(f'라이브 앵커 {len(anchors)}개 로드', 3000)

    # ==================================================================
    # 탭 — 터틀봇 (좌표 선택 → 이동, q1_turtlebot/goto_node)
    # ==================================================================

    def _build_turtlebot_tab(self):
        w = QWidget()
        v = QVBoxLayout(w)

        # goto 노드 실행
        run_box = QGroupBox('GoTo 노드')
        rg = QHBoxLayout(run_box)
        rg.addWidget(QLabel('시리얼 포트:'))
        self.tb_port = QLineEdit('/dev/ttyUSB0')
        rg.addWidget(self.tb_port)
        btn_run = QPushButton('실행')
        btn_run.clicked.connect(self._tb_run)
        btn_stop = QPushButton('중지')
        btn_stop.clicked.connect(self._tb_stop)
        rg.addWidget(btn_run)
        rg.addWidget(btn_stop)
        v.addWidget(run_box)

        # 좌표 선택 → 이동
        goal_box = QGroupBox('목표 좌표 이동 (/goal_pos)')
        gg = QHBoxLayout(goal_box)
        gg.addWidget(QLabel('X(m):'))
        self.tb_x = QDoubleSpinBox(); self.tb_x.setRange(-10, 10); self.tb_x.setSingleStep(0.1)
        gg.addWidget(self.tb_x)
        gg.addWidget(QLabel('Y(m):'))
        self.tb_y = QDoubleSpinBox(); self.tb_y.setRange(-10, 10); self.tb_y.setSingleStep(0.1)
        gg.addWidget(self.tb_y)
        btn_go = QPushButton('이동')
        btn_go.setStyleSheet('font-weight:bold;')
        btn_go.clicked.connect(self._tb_goto)
        btn_halt = QPushButton('정지')
        btn_halt.clicked.connect(self._tb_halt)
        gg.addWidget(btn_go)
        gg.addWidget(btn_halt)
        v.addWidget(goal_box)

        # RViz 클릭 이동
        click_box = QGroupBox('RViz 클릭으로 좌표 선택')
        cb = QHBoxLayout(click_box)
        self.btn_tb_click = QPushButton('RViz 클릭 이동 켜기/끄기')
        self.btn_tb_click.clicked.connect(self._tb_click_toggle)
        cb.addWidget(self.btn_tb_click)
        cb.addWidget(QLabel('→ RViz의 "Publish Point" 도구로 바닥을 클릭하면 그 좌표로 이동'))
        cb.addStretch(1)
        v.addWidget(click_box)

        # 상태
        self.tb_pos_label = QLabel('위치: -')
        self.tb_status_label = QLabel('상태: -')
        v.addWidget(self.tb_pos_label)
        v.addWidget(self.tb_status_label)

        note = QLabel(
            '※ "실행"으로 goto_node 를 띄우거나, 외부에서 이미 띄웠다면 바로 좌표 이동 가능.\n'
            '※ 좌표는 UWB 월드 (앵커 박스 기준). RViz 클릭 좌표도 같은 프레임(world)이어야 합니다.\n'
            '※ goto_node 는 시리얼 UWB 로 자기 위치를 추적해 /cmd_vel 로 주행합니다.')
        note.setStyleSheet('color:#888;')
        v.addWidget(note)

        v.addWidget(QLabel('GoTo 로그:'))
        self.tb_log = QPlainTextEdit()
        self.tb_log.setReadOnly(True)
        self.tb_log.setFont(QFont('Monospace', 9))
        v.addWidget(self.tb_log, 1)
        return w

    def _tb_run(self):
        if self.tb_proc.is_running():
            self.tb_log.appendPlainText('[goto] 이미 실행 중')
            return
        self.tb_proc = ManagedProcess(
            ['ros2', 'launch', 'q1_turtlebot', 'goto.launch.py',
             f'serial_port:={self.tb_port.text().strip()}'])
        self.tb_proc.start()
        self.tb_log.appendPlainText('[goto] goto_node 실행')
        self._toast('터틀봇 GoTo 노드 실행', 'info')

    def _tb_stop(self):
        if self.tb_proc.is_running():
            self.tb_proc.stop()
            self.tb_log.appendPlainText('[goto] 중지')
        self._toast('터틀봇 GoTo 노드 중지', 'info')

    def _tb_goto(self):
        x, y = self.tb_x.value(), self.tb_y.value()
        self.link.goto_goal(x, y)
        self.tb_log.appendPlainText(f'[goto] 목표 발행 → ({x:.2f}, {y:.2f})')
        self._toast(f'터틀봇 이동: ({x:.2f}, {y:.2f})', 'ok')

    def _tb_halt(self):
        # 현재 위치를 목표로 발행 → tolerance 내라 즉시 정지
        pos = self.link.tb_snapshot()['pos']
        self.link.goto_goal(pos[0], pos[1])
        self.tb_log.appendPlainText(f'[goto] 정지(현재 위치 목표) ({pos[0]:.2f}, {pos[1]:.2f})')
        self._toast('터틀봇 정지', 'warn')

    def _tb_click_toggle(self):
        if self.click_proc.is_running():
            self.click_proc.stop()
            self.tb_log.appendPlainText('[click] RViz 클릭 이동 끔')
            self._toast('RViz 클릭 이동 끔', 'info')
        else:
            self.click_proc = ManagedProcess(
                ['ros2', 'run', 'q1_gateway', 'click_bridge', '--ros-args',
                 '-p', 'target_topic:=/goal_pos',
                 '-p', 'prompt_altitude:=false',
                 '-p', 'expected_frame:=world'])
            self.click_proc.start()
            self.tb_log.appendPlainText('[click] RViz 클릭 이동 켬 (Publish Point 클릭→/goal_pos)')
            self._toast('RViz 클릭 이동 켬', 'ok')

    # ==================================================================
    # 폴링 갱신
    # ==================================================================

    def _refresh(self):
        snap = self.link.snapshot()

        ready_bits = []
        for r, n in enumerate(self.cf_names):
            s = snap.get(n)
            if s is None:
                continue
            ready = s['ready']
            fresh = s['odom_fresh']
            px, py, pz = s['pos']
            ready_bits.append(f'{n}{"●" if ready else "○"}')

            self._set_cell(r, 1, '● ready' if ready else '○ -',
                           QColor('#2ecc71') if ready else QColor('#888'))
            bv = s['battery']
            bcol = QColor('#c0392b') if (0.1 < bv < 3.3) else QColor('#000')
            self._set_cell(r, 2, f'{bv:.2f}' if bv > 0.1 else '-', bcol)
            fg = QColor('#000') if fresh else QColor('#aaa')
            self._set_cell(r, 3, f'{px:.2f}', fg)
            self._set_cell(r, 4, f'{py:.2f}', fg)
            self._set_cell(r, 5, f'{pz:.2f}', fg)
            self._set_cell(r, 6, s['follow_status'] or '-', fg)

        self.ready_label.setText('드라이버 ready: ' + ('  '.join(ready_bits) or '-'))

        # 연결 상태 전이 감지 → 토스트/소리 (실제 연결 성공/끊김은 비동기라 여기서 포착)
        for n in self.cf_names:
            s = snap.get(n)
            if s is None:
                continue
            cur = s['ready']
            if cur != self._prev_ready.get(n, False):
                if cur:
                    self._toast(f'{n} 연결됨 (준비 완료)', 'ok', beep=True)
                else:
                    self._toast(f'{n} 연결 해제됨', 'warn', beep=True)
                self._prev_ready[n] = cur

        # 연결 탭 상태 열 갱신
        for r, n in enumerate(self.cf_names):
            s = snap.get(n)
            if s is None or r >= self.conn_table.rowCount():
                continue
            item = self.conn_table.item(r, 4)
            if item is not None:
                if s['ready']:
                    item.setText('● 준비')
                    item.setForeground(QColor('#2ecc71'))
                else:
                    item.setText('○ 미연결')
                    item.setForeground(QColor('#888'))

        self._update_info_panel(snap)

        # 백엔드 / 모드 프로세스 stdout tail
        self._tail_proc(self.backend_proc, self.backend_log, '_backend_text')
        mode_proc = None
        if self.follow_proc.is_running():
            mode_proc = self.follow_proc
        elif self.swarm_proc.is_running():
            mode_proc = self.swarm_proc
        if mode_proc is not None:
            self._tail_proc(mode_proc, self.mode_log, '_mode_text')
        self._tail_proc(self.tb_proc, self.tb_log, '_tb_text')

        # 터틀봇 상태
        tb = self.link.tb_snapshot()
        px, py = tb['pos']
        self.tb_pos_label.setText(
            f"위치: ({px:.2f}, {py:.2f})" + ('' if tb['fresh'] else '  (수신 끊김)'))
        self.tb_status_label.setText(f"상태: {tb['status'] or '-'}")

    _CHARGE_TXT = {0: '알수없음', 1: '충전중', 2: '방전중', 3: '미충전', 4: '완충'}

    def _update_info_panel(self, snap):
        # 선택 드론 ('전체'면 첫 드론)
        sel = self.ctl_drone.currentText()
        name = self.cf_names[0] if sel == '전체' else sel
        s = snap.get(name)
        if s is None:
            return
        deg = math.degrees
        gx, gy, gz = s['gyro']
        rr, pp, yy = s['attitude']
        ax, ay, az = s['accel']
        px, py, pz = s['pos']
        vx, vy, vz = s['vel']
        imu_fresh = s.get('imu_fresh', False)

        self.info['sel'].setText(
            f"{name}   {'● ready' if s['ready'] else '○ 미준비'}   "
            f"{'odom 수신' if s['odom_fresh'] else 'odom 끊김'}")
        bv = s['battery']
        charge = self._CHARGE_TXT.get(s.get('charge_status', 0), '?')
        self.info['battery'].setText(
            f"{bv:.2f} V   {s.get('battery_pct', 0.0)*100:.0f}%   [{charge}]"
            if bv > 0.1 else '-')
        lq = s.get('link_quality', 0.0)
        self.info['radio'].setText(
            f"링크품질 {lq:.0f}%   RSSI {s.get('rssi', 0.0):.0f}")
        if imu_fresh:
            self.info['gyro'].setText(
                f"x {deg(gx):+6.1f}  y {deg(gy):+6.1f}  z {deg(gz):+6.1f}")
            self.info['attitude'].setText(
                f"roll {deg(rr):+6.1f}  pitch {deg(pp):+6.1f}  yaw {deg(yy):+6.1f}")
            self.info['accel'].setText(f"x {ax:+6.2f}  y {ay:+6.2f}  z {az:+6.2f}")
        else:
            for k in ('gyro', 'attitude', 'accel'):
                self.info[k].setText('- (IMU 미수신)')
        self.info['pos'].setText(f"x {px:+.2f}  y {py:+.2f}  z {pz:+.2f}")
        self.info['vel'].setText(f"vx {vx:+.2f}  vy {vy:+.2f}  vz {vz:+.2f}")

    def _tail_proc(self, proc, widget, cache_attr):
        """실행 중 프로세스 stdout 을 위젯에 반영(변경 시에만 전체 교체)."""
        if proc is None or not proc.is_running():
            return
        text = proc.text()
        if getattr(self, cache_attr, None) != text:
            setattr(self, cache_attr, text)
            widget.setPlainText(text)
            widget.verticalScrollBar().setValue(
                widget.verticalScrollBar().maximum())

    def _set_cell(self, r, c, text, color=None):
        item = self.status_table.item(r, c)
        if item is None:
            item = QTableWidgetItem()
            self.status_table.setItem(r, c, item)
        item.setText(text)
        if color is not None:
            item.setForeground(color)

    def closeEvent(self, event):
        for proc in (self.backend_proc, self.follow_proc, self.swarm_proc,
                     self.rviz_proc, self.tb_proc, self.click_proc):
            try:
                proc.stop()
            except Exception:
                pass
        event.accept()


def main(args=None):
    link, spin_thread = start_ros_link()

    app = QApplication(sys.argv)
    win = MissionControl(link)
    win.show()
    try:
        code = app.exec_()
    finally:
        import rclpy
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)
    sys.exit(code)


if __name__ == '__main__':
    main()
