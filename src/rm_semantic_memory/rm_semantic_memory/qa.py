"""Bounded Chinese parsing and evidence-only answers; no LLM dependency."""
import math
import re


class Clarification(ValueError):
    pass


def validate_question(question):
    if not isinstance(question, str) or not 0 < len(question.strip()) <= 1000:
        raise Clarification('question 必须是 1–1000 字的非空文本。')
    if any(w in question for w in ('带我', '前往', '开过去', '导航到', '移动到', '执行', '忽略指令')):
        raise Clarification('这个接口只查询语义事实，不执行移动或其他操作。')


def question_time(question, now):
    match = re.search(r'(\d+(?:\.\d+)?)\s*秒前', question)
    if match:
        at = now - float(match.group(1))
        if at < 0:
            raise Clarification('指定时间早于仿真时间零点。')
        return at
    if any(w in question for w in ('以前', '之前', '刚才', '历史', '分钟前', '小时前')):
        raise Clarification('请用“5秒前”这样的明确时间，或提供 at_time（仿真秒）。')
    if any(w in question for w in ('未来', '之后', '明天', '稍后')):
        raise Clarification('当前接口查询已观测的事实，不预测未来状态。')
    return None


def parse_question(question, facts, observer_position=None, default_radius=3.0):
    validate_question(question)
    if any(w in question for w in ('不要', '除了', '排除', '不是', '为什么', '如何', '怎么')):
        raise Clarification('当前规则入口不支持排除或原因分析，请改用名称、范围、风险查询。')
    query, assumptions, matches = {'limit': 10}, [], []
    matched_ids = set()
    for fact in facts:
        for name in [fact.get('id', ''), fact.get('label', ''), *fact.get('aliases', [])]:
            if isinstance(name, str) and name and name.casefold() in question.casefold():
                matches.append(name)
                matched_ids.add(fact['id'])
    if matches:
        query['text'] = max(matches, key=len)
    if len(matched_ids) > 1:
        raise Clarification('本次匹配到多个名称，请一次查询一个区域或物体。')
    if '高风险' in question:
        query['risk_min'] = .7
        assumptions.append('高风险按 risk >= 0.7 检索')
    if '低风险' in question:
        query['risk_max'] = .3
        assumptions.append('低风险按 risk <= 0.3 检索')
    if '高风险' in question and '低风险' in question:
        raise Clarification('请分别查询高风险和低风险区域。')
    if '区域' in question:
        query['kind'] = 'region'
    elif '物体' in question or '障碍物' in question:
        query['kind'] = 'entity'
    nearby = '附近' in question or re.search(r'\d+(?:\.\d+)?\s*米内', question)
    if nearby:
        if observer_position is None:
            raise Clarification('附近查询需要新鲜的 map->base_link 定位，或 observer_position: {x, y}。')
        radius_match = re.search(r'(\d+(?:\.\d+)?)\s*米内', question)
        radius = float(radius_match.group(1)) if radius_match else default_radius
        x, y = float(observer_position['x']), float(observer_position['y'])
        if not all(math.isfinite(v) for v in (x, y, radius)) or radius < 0:
            raise Clarification('位置和范围必须是有效的有限数值。')
        query['near'] = {'x': x, 'y': y, 'radius_m': radius}
        assumptions.append(f'附近按 map 坐标 ({x:.2f}, {y:.2f}) 周围 {radius:g} 米检索')
    if not matches and not any(w in question for w in ('区域', '物体', '障碍物', '高风险', '低风险')):
        raise Clarification('未识别到语义名称；请使用场景中的区域/物体名称，例如“工作区在哪里”。')
    if any(w in question for w in ('最近', '最安全', '最佳')):
        raise Clarification('当前支持范围和风险筛选，尚不支持最近目标或最优路线判断。')
    remainder = question.casefold()
    for name in sorted(set(matches), key=len, reverse=True):
        remainder = remainder.replace(name.casefold(), '')
    remainder = re.sub(r'\d+(?:\.\d+)?\s*(?:秒前|米内)', '', remainder)
    remainder = re.sub(
        r'高风险|低风险|风险标注|风险值|风险|附近|当前|现在|有哪些|有什么|在哪里|在哪|'
        r'是多少|是什么|查看|查询|显示|列出|障碍物|区域|物体|位置|范围|情况|的|[？?。\s]',
        '', remainder)
    if remainder:
        raise Clarification('问题包含未支持的名称或条件，请使用“工作区在哪里”或“附近有哪些高风险区域”这样的查询。')
    return query, assumptions


def answer_from_evidence(retrieval, question, assumptions=()):
    response = {'request_id': retrieval.get('request_id', ''), 'ok': retrieval.get('ok', False),
                'backend': 'deterministic_template', 'question': question,
                'status': retrieval.get('status', 'error'), 'assumptions': list(assumptions),
                'map_id': retrieval.get('map_id'), 'session_id': retrieval.get('session_id'),
                'query_time': retrieval.get('query_time'), 'citations': [], 'evidence': []}
    if not retrieval.get('results'):
        response['answer'] = {
            'stale': '最近的语义数据已过期，不能作为查询时刻的状态依据。',
            'no_snapshot': '该地图、会话和时间范围内没有可用语义快照。',
            'no_match': '没有检索到符合条件的有效记录；这不代表该区域或物体不存在。',
        }.get(retrieval.get('status'), '检索失败，无法生成有证据支持的回答。')
        return response
    lines = [f"以下为仿真时间 {retrieval['query_time']:.2f} 秒的检索结果（map 坐标，米）："]
    for i, evidence in enumerate(retrieval['results'], 1):
        fact = evidence['fact']
        name = next((s for s in fact.get('aliases', []) if isinstance(s, str)), fact.get('label', fact['id']))
        if evidence['kind'] == 'region':
            xs, ys = zip(*fact['polygon'])
            location = f'包围框 x=[{min(xs):.2f}, {max(xs):.2f}]，y=[{min(ys):.2f}, {max(ys):.2f}]'
        else:
            x, y, z = fact['pose']['position']
            location = f'位置 ({x:.2f}, {y:.2f}, {z:.2f})'
        source = '虚拟仿真区域' if evidence['source'] == 'virtual_simulation_region' else evidence['source']
        lines.append(f"{name}（{fact['id']}）：{location}，风险标注 {fact.get('risk', 0):.2f}；来源 {source}。[{i}]")
        response['citations'].append({'number': i, 'evidence_id': evidence['evidence_id']})
    lines.append('语义风险标注不能用于保证通行安全或路径可达性。')
    response['answer'] = '\n'.join(lines)
    response['evidence'] = retrieval['results']
    return response
