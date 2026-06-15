"""파라미터 yaml 읽기/저장 — 주석을 보존하는 라인 기반 편집.

q1_crazyflie/config/*.yaml 은 한국어 주석이 풍부하다. ruamel.yaml 이 없는
환경이라 PyYAML 로 저장하면 주석이 전부 사라진다. 그래서:

  - 읽기: PyYAML 로 `<node>: ros__parameters:` 블록을 평평한 dict 로 파싱(표시용).
  - 저장: 파일을 줄 단위로 열어, 편집 대상 key 의 '값' 부분만 정규식으로 교체.
    들여쓰기와 인라인 주석(# ...)은 그대로 둔다.

스칼라(`key: 0.4`)와 인라인 리스트(`key: [0.3, 6.1]`)만 다룬다. 블록 리스트
(uris 처럼 여러 줄)는 편집 대상에서 제외한다.
"""

import re

import yaml


def load_params(path):
    """yaml 파일에서 첫 노드의 ros__parameters dict 반환 (없으면 {})."""
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    for _node, body in data.items():
        if isinstance(body, dict) and 'ros__parameters' in body:
            return body['ros__parameters'] or {}
    return {}


def _format_value(value):
    """파이썬 값 → yaml 인라인 표현."""
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, (list, tuple)):
        return '[' + ', '.join(_format_value(v) for v in value) + ']'
    if isinstance(value, str):
        # 태그 ID 등은 따옴표로 감싸 안전하게
        return f'"{value}"'
    return str(value)


# key: value  (선택적 인라인 주석) — value 그룹만 교체
_LINE_RE_TMPL = r'^(?P<indent>\s*){key}:\s*(?P<val>.*?)(?P<comment>\s*#.*)?$'


def update_param_lines(path, updates):
    """updates: {key: value} 를 파일의 해당 줄 값만 바꿔 저장.

    반환: 실제로 갱신된 key 집합. 못 찾은 key 는 무시(반환 집합에 없음).
    """
    with open(path, 'r', encoding='utf-8') as f:
        lines = f.readlines()

    done = set()
    for key, value in updates.items():
        pat = re.compile(_LINE_RE_TMPL.format(key=re.escape(key)))
        for i, line in enumerate(lines):
            m = pat.match(line.rstrip('\n'))
            if not m:
                continue
            # 블록 리스트(값이 비고 다음 줄부터 '- ...')는 건드리지 않음
            if m.group('val').strip() == '':
                continue
            comment = m.group('comment') or ''
            newline = f"{m.group('indent')}{key}: {_format_value(value)}{comment}\n"
            lines[i] = newline
            done.add(key)
            break

    with open(path, 'w', encoding='utf-8') as f:
        f.writelines(lines)
    return done
