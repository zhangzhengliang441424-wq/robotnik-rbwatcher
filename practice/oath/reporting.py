"""Portable Chinese result viewer. HTML and CSS only, safe to open offline."""
import json
from collections import defaultdict
from html import escape

VEHICLES = {'robot': '一号车', 'robot_2': '二号车', 'robot_3': '三号车', 'uav_1': '无人机', 'uav_2': '二号无人机'}
METHODS = {'oath': 'OATH', 'oath_scarcity': 'OATH 稀缺能力保护',
           'nearest': '最近邻', 'euclid_nearest': '直线最近邻', 'dijkstra_nearest': '路网最近邻'}
SOURCES = {'model': '离线运动模型', 'ros': 'ROS 2', 'replay': '地面回放与 PX4 软件在环',
           'field': '现场'}
STATES = {'succeeded': '完成', 'failed': '失败', 'interrupted': '中断'}
SCENARIOS = {'ground': '双车八点巡检', 'air-ground': '空地动态巡检', 'review': '空地接力复检',
             'paired': '同一设备空地协同', 'choice': '车机互选巡检', 'multi': '多车多机巡检',
             'always-online': '空地全在线对照'}


def label(row):
    method = row['algorithm']
    base = method.split('@', 1)[0]
    if method in METHODS:
        text = METHODS[method]
    elif row.get('module'):
        text = f"{row['module']} · {base[:10]}"
    elif '@' in method:
        est = row.get('estimator_name') or method.split('@', 1)[1][:10]
        text = f"{METHODS.get(base, '自定义 · ' + base[:10])} + {est}"
    else:
        text = '自定义 · ' + method[:10]
    return escape(text)


def timeline(path, row):
    events = [json.loads(line) for line in (path / 'events.jsonl').read_text().splitlines()]
    stats = json.loads((path / 'status.json').read_text())['metrics']
    first = next((e['sim_s'] for e in events if e['event'] == 'executing'), 0.)
    origin = stats.get('start_s') if stats.get('start_s') is not None else first
    lanes, active, log = defaultdict(list), {}, []
    duration = max(.001, row['sim_s'])
    for event in events:
        kind = event['event']
        now = max(0., (event['sim_s'] or 0.) - origin)
        robot, task = event.get('robot'), event.get('task')
        if kind == 'executing':
            active[event['token']] = now
        elif kind in STATES:
            start = active.pop(event['token'])
            text = f"{task} · {STATES[kind]} · {start:.2f} 至 {now:.2f} 秒"
            style = f"left:{100 * start / duration:.4f}%;width:{100 * (now - start) / duration:.4f}%"
            lanes[robot].append(f'<span class="{kind}" style="{style}" title="{escape(text)}">'
                                f'{escape(task)}</span>')
        elif kind == 'scheduled':
            op = {'add_task': '加单', 'offline': '下线', 'online': '恢复', 'set_priority': '修改优先级'}
            who = event['data'].get('id') or event['data'].get('robot', '')
            log.append(f"{now:g} 秒 {escape(who)} {op.get(event['operation'], '事件')}")
        elif kind == 'algorithm' and event['operation'] == 'add_task':
            req = event['data']
            log.append(f"{now:g} 秒 程序追加 {escape(req['id'])} "
                       f"（关联 {escape(req.get('review_of') or '无')}）")
    tracks = []
    for robot, bars in sorted(lanes.items()):
        title = escape(VEHICLES.get(robot, robot))
        tracks.append(f'<div class="lane"><b>{title}</b><div class="track {escape(robot)}">'
                      f'{"".join(bars)}</div></div>')
    return (f'<details><summary>{label(row)} · 任务时间线</summary>'
            f'<div class="axis"><span>0 秒</span><span>{duration / 2:g}</span><span>{duration:g} 秒</span></div>'
            f'{"".join(tracks)}<p>{"　/　".join(log)}</p><small>记录目录　{escape(path.name)}</small></details>')


def spread(summary, metric):
    value, deviation = summary[metric + '_mean'], summary[metric + '_sd']
    return f'{value:.2f}' if deviation == '' else f'{value:.2f} <small>± {deviation:.2f}</small>'


def overview(rows, summaries):
    """Show matched samples only and link each included seed to its detailed timeline."""
    if len({row['seed'] for row in rows}) < 2:
        return ''
    matched = defaultdict(list)
    names, anchors = {}, {}
    for row in rows:
        if row['verified']:
            names[row['algorithm']] = label(row)
            anchors[row['cohort'], str(row['seed'])] = escape(row['group'])
    for item in summaries:
        matched[item['cohort']].append(item)
    cards = []
    for key, sample in matched.items():
        head = sample[0]
        title = escape(SCENARIOS.get(head['scenario'], head['scenario']))
        seeds = ' '.join(f'<a href="#run-{anchors[key, s]}">种子 {escape(s)}</a>'
                         for s in head['seeds'].split())
        results = ''.join(f'<tr><th>{names[row["algorithm"]]}</th><td>{spread(row, "sim_s")}</td>'
                          f'<td>{spread(row, "ground_m")}</td></tr>'
                          for row in sorted(sample, key=lambda r: (r['sim_s_mean'], r['ground_m_mean'])))
        cards.append(f"""<article><p class="meta">配对种子 {head['n']} / {head['requested_seeds']}</p>
<h3>{title}</h3><table><thead><tr><th>分配器</th><th>用时 / 秒</th><th>地面 / 米</th></tr></thead>
<tbody>{results}</tbody></table><nav>{seeds}</nav></article>""")
    if not cards:
        return '<aside>没有可同时比较的种子。请检查未通过的实验和各方法实际生成的任务。</aside>'
    return f"""<h2>跨种子对照</h2>
<p class="note">表中为均值 ± 样本标准差。每组只纳入任务和条件一致、全部方法均通过的种子。
只有一个配对样本时仅显示该次结果。点击种子查看当次派单。</p>
<div class="overview">{''.join(cards)}</div><h2>逐轮记录</h2>"""


def render(rows, paths, output, summaries=()):
    groups, failures = defaultdict(list), []
    for row, path in zip(rows, paths, strict=True):
        if row['verified']:
            groups[row['group']].append((row, path))
        else:
            failures.append(f"<li>{escape(path.name)}　{escape(row['error'])}</li>")
    sections = []
    for group, trials in groups.items():
        head = trials[0][0]
        entries, charts = [], []
        has_poses = any('localization' in row for row, _ in trials)
        has_est = any(row.get('estimator_name') for row, _ in trials)
        pose_header = '<th>真值里程 / 米</th><th>两车中较大的定位 P95 / 米</th>' if has_poses else ''
        est_header = '<th>预处理 / 毫秒</th>' if has_est else ''
        longest = max(max(r['sim_s'] for r, _ in trials), .001)
        for row, path in sorted(trials, key=lambda item: item[0]['sim_s']):
            size = 100 * row['sim_s'] / longest
            poses = ''
            if has_poses:
                error = row.get('worst_ground_p95_m')
                distance = row.get('gazebo_ground_m')
                truth = '—' if distance is None else f'{distance:.2f}'
                p95 = '—' if error is None else f'{error:.3f}'
                poses = f'<td>{truth}</td><td>{p95}</td>'
            est_cell = ''
            if has_est:
                est_name = escape(row.get('estimator_name') or '—')
                prep_ms = row.get('estimator_preprocess_ms', 0.0)
                est_cell = f'<td>{est_name} ({prep_ms:.1f})</td>'
            entries.append(f"""<tr><th>{label(row)}</th><td>{row['completed']}/{row['total']}</td>
<td class="bar" style="--size:{size:.3f}%">{row['sim_s']:.2f}</td><td>{row['ground_m']:.2f}</td>{poses}
<td>{row['sorties']}</td><td>{row['interruptions']} / {row['failures']}</td>{est_cell}
<td>{row['mean_allocation_ms']:.2f}</td></tr>""")
            charts.append(timeline(path, row))
        environment = SOURCES.get(head['backend'], head['backend'])
        if head.get('flight') == 'gazebo':
            environment += ' 与 PX4 共用 Gazebo'
        elif head.get('flight') == 'sitl' and head['backend'] == 'ros':
            environment += ' 与独立 PX4 SIH'
        if head.get('localization'):
            environment += '　·　AMCL 定位' if head['localization'] == 'amcl' else '　·　真值定位'
            if head.get('arrival_check') in ('position', 'pose'):
                environment += '　·　只看位置' if head['arrival_check'] == 'position' else '　·　位置及朝向'
        sections.append(f"""<section id="run-{escape(group)}"><p class="meta">{escape(environment)}　·　种子 {head['seed']}</p>
<h2>{escape(SCENARIOS.get(head['scenario'], head['scenario']))}</h2>
<div class="scroll"><table><thead><tr><th>算法</th><th>完成</th><th>场景用时 / 秒</th>
<th>地面合计 / 米</th>{pose_header}<th>架次</th><th>中断 / 失败</th>{est_header}<th>平均分配 / 毫秒</th></tr></thead>
<tbody>{''.join(entries)}</tbody></table></div>{''.join(charts)}</section>""")
    if failures:
        sections.append(f'<section><h2>未通过核验</h2><ul>{"".join(failures)}</ul></section>')
    html = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>变电站巡检实验对照</title>
<style>{CSS}</style><main>
<header><p class="meta">变电站　/　巡检实验</p><h1>同一组任务，分配结果有何不同</h1>
<p>共 {len(rows)} 次实验，{len(rows) - len(failures)} 次通过核验。相同环境、种子与任务分为一组。</p></header>
<aside>先看任务完成数，再比较时间和地面行程。展开时间线可查看每台设备的任务顺序。
红色斜纹表示中断或失败。色块对应任务编号，悬停查看具体时刻。<br>
离线模型只比较调度。软件在环的飞行耗时单列在各次实验的 audit.json 里。
平均分配用时受运行机器影响，计入算法计算和接口开销。
{'跨种子的均值和样本标准差见 by-method.csv，仅纳入所有方法均通过且任务一致的配对实验。' if (output / 'by-method.csv').exists() else ''}</aside>
{overview(rows, summaries)}{''.join(sections)}<footer>原始数据保存在 summary.csv 和 summary.json。每轮的任务与证据索引见 checked-tasks.csv。</footer>
</main></html>"""
    (output / 'report.html').write_text(html, encoding='utf-8')


CSS = """
*{box-sizing:border-box}body{margin:0;background:#eef3f6;color:#172d40;font:15px/1.7 system-ui,sans-serif}
main{max-width:1080px;margin:auto;padding:32px 16px}header,section,aside{border-radius:14px;padding:26px 30px}
header{background:#142e42;color:#fff}header .meta{color:#85dbcc}h1,h2,p{margin:0}h1{font-size:clamp(23px,4vw,34px);margin:.2em 0}
aside,footer{font-size:14px;color:#455c70;padding:20px 4px}section{background:white;margin:0 0 20px;border:1px solid #dce5eb}
.meta{color:#17786d;font-weight:700;letter-spacing:.06em}h2{font-size:23px;margin:4px 0 16px}
.scroll{overflow-x:auto}table{border-collapse:collapse;width:100%;margin-bottom:20px;font-variant-numeric:tabular-nums}
td,th{padding:12px 9px;border-bottom:1px solid #dfebee;text-align:right;white-space:nowrap;font-size:14px}
thead{color:#4a6679;background:#f2f6f8}th:first-child{text-align:left}
.bar{font-weight:650;background:linear-gradient(to right,#d3efe9 var(--size),transparent var(--size));background-size:100% 72%;background-position:center;background-repeat:no-repeat}
details{border-top:1px solid #e3ebef;padding:10px 0}summary{cursor:pointer;font-weight:600;color:#235a7c}
.lane,.axis{display:flex;gap:8px;align-items:center;margin:7px 0}.lane b{width:64px;font-size:13px}
.axis{font-size:12px;color:#526b7e;justify-content:space-between;padding-left:72px}
.track{position:relative;height:30px;flex:1;background:#eaf0f4;border-radius:4px;overflow:hidden}
.track span{position:absolute;text-align:center;white-space:nowrap;border-right:1px solid white;
color:#fff;font:600 12px/30px system-ui;background:#13786f;overflow:hidden;min-width:2px}
.robot_2 span{background:#355da3}.robot_3 span{background:#2d6a4f}.uav_1 span{background:#89511f}.uav_2 span{background:#a45a16}
.track .failed,.track .interrupted{background:repeating-linear-gradient(120deg,#9e3444,#9e3444 4px,#bf4e5c 4px,#bf4e5c 7px)}
details p,small{font-size:13px;color:#53697a;overflow-wrap:anywhere}
.overview{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,480px),1fr));gap:16px;margin:16px 0 28px}
article{min-width:0;background:white;border-radius:14px;padding:20px;border:1px solid #dce5eb}
h3{margin:2px 0 12px;font-size:20px;overflow-wrap:anywhere}
article :is(th,td){font-size:13px;padding:10px 5px}article th:first-child{white-space:normal;overflow-wrap:anywhere}
article small{font-size:12px}.note{font-size:14px;color:#526b7e}
nav{display:flex;gap:8px;flex-wrap:wrap}nav a{font-weight:600;color:#14685e;padding:4px 10px;background:#e8f6f2;border-radius:6px}
section{scroll-margin-top:12px}section:target{outline:2px solid #228778}
@media(max-width:780px){
main{padding:14px 8px}header,section{padding:17px 12px}
table,tbody,td,th{display:block}thead{display:none}
tr{display:grid;grid-template-columns:1fr 1fr;border:1px solid #e1eaef;border-radius:8px;margin:12px 0}
th:first-child{grid-column:1/-1;color:#264960;background:#f2f6f8;overflow-wrap:anywhere;white-space:normal}
td{display:flex;justify-content:space-between;gap:4px;padding:6px 7px;font-size:13px;border:0}
td:before{font-size:12px;color:#3b586b;font-weight:400}
article{padding:16px 12px}article tr{grid-template-columns:1fr}article td{align-items:baseline;justify-content:flex-end}
article td:before{margin-right:auto}article td:nth-child(2):before{content:"用时 / 秒"}article td:nth-child(3):before{content:"地面 / 米"}
td:nth-child(2):before{content:"完成"}td:nth-child(3):before{content:"场景秒数"}
td:nth-child(4):before{content:"地面米数"}td:nth-child(5):before{content:"架次"}
td:nth-child(6):before{content:"中断 / 失败"}td:nth-child(7):before{content:"分配毫秒"}
.lane b{width:45px}.axis{padding-left:53px}.track span{font-size:10px}
}
"""
