"""Read-only map/log data for the top-view monitor; no ROS publishers or controls."""
import math
import re
from datetime import datetime, timedelta, timezone
from pathlib import Path

SHANGHAI = timezone(timedelta(hours=8))
NUMBER = r'[-+\d.eE]+'
POSE = re.compile(r'Pose input: frame=(\S+) stamp=(' + NUMBER + r') age=(' + NUMBER +
                  r') s xyz=\((' + NUMBER + r'), (' + NUMBER + r'), (' + NUMBER +
                  r')\) yaw=(' + NUMBER + r') rad accepted=(True|False)')
TRANSITION = re.compile(r'Mission: \w+/\w* -> (\w+)/(\w*)')
CLOCK = re.compile(r'(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d,\d{3})')
ROUTE_TARGET = re.compile(r'Carpet route: destination=(\w+) via_index=(\d+).*?target=\((' + NUMBER + r'), (' + NUMBER + r')\)')
ENTRY = re.compile(r'entry=\((' + NUMBER + r'), (' + NUMBER + r')\)')


def map_settings(settings):
    b = settings['map']['bounds']
    margin = settings['flight']['vehicle_radius_m'] + settings['flight']['safety_clearance_m']
    return dict(bounds=[b[k] for k in ('x_min_m', 'x_max_m', 'y_min_m', 'y_max_m')],
                start=settings['carpet_navigation']['start_xy_m'], vias=settings['carpet_navigation']['via_points_xy_m'],
                goal=settings['carpet_navigation']['goal_xy_m'], margin=margin,
                radars=[dict(name=o['name'], x=o['x_m'], y=o['y_m'], radius=o['radius_m'],
                             planning_radius=o['radius_m'] + margin + settings['navigation']['planner']['radar_clearance_m']) for o in settings['map']['obstacles']])


def log_file(path):
    path = Path(path).expanduser().resolve()
    if path.is_dir():
        files = sorted(path.glob('gate_mission-mission*.log'))
        if not files:
            raise ValueError('No gate_mission-mission*.log in ' + str(path))
        path = files[-1]
    if not path.is_file():
        raise ValueError('Log does not exist: ' + str(path))
    return path


def parse_log(path, settings):
    path = log_file(path)
    poses, events = [], []
    for line in path.read_text(errors='replace').splitlines():
        found = POSE.search(line)
        if found:
            frame, stamp, age, x, y, z, yaw, accepted = found.groups()
            values = list(map(float, (stamp, x, y, z, yaw)))
            if frame == settings['frames']['map_frame'] and all(map(math.isfinite, values)):
                poses.append(values)
            continue
        clock = CLOCK.search(line)
        if not clock:
            continue
        stamp = datetime.strptime(clock[1], '%Y-%m-%d %H:%M:%S,%f').replace(tzinfo=SHANGHAI).timestamp()
        target = ROUTE_TARGET.search(line)
        if target:
            phase, index, x, y = target.groups()
            events.append(dict(stamp=stamp, kind='target', phase=phase, via_index=int(index),
                               target=[float(x), float(y)], message='当前路线目标'))
            continue
        transition = TRANSITION.search(line)
        if transition:
            events.append(dict(stamp=stamp, kind='transition', state=transition[1], phase=transition[2],
                               message=transition[1] + '/' + transition[2]))
        elif 'Mission stopped:' in line:
            events.append(dict(stamp=stamp, kind='error', message=line.split('Mission stopped:', 1)[1].strip()))
        elif 'Carpet entry:' in line:
            entry = ENTRY.search(line)
            if entry:
                events.append(dict(stamp=stamp, kind='entry', target=[float(entry[1]), float(entry[2])],
                                   message='进入定位毯'))
    poses.sort(key=lambda row: row[0])
    events.sort(key=lambda event: event['stamp'])
    if not poses:
        raise ValueError('No recorded Pose input with map coordinates in ' + str(path))
    return dict(mode='replay', source=str(path), map=map_settings(settings), poses=poses,
                first=poses[0], events=events, route=[], mission={}, received_at=None)


def closest_pose(data, stamp):
    return min(data['poses'], key=lambda row: abs(row[0] - stamp))


def render_log_map(data, output):
    """Standalone scientific plot; no control or simulation output is implied."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    from matplotlib.patches import Circle, Rectangle
    font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    plt.rcParams['axes.unicode_minus'] = False
    fig, ax = plt.subplots(figsize=(10.5, 9), dpi=160)
    fig.patch.set_facecolor('#f8fafc')
    ax.set_aspect('equal')
    m = data['map']; xmin, xmax, ymin, ymax = m['bounds']
    ax.add_patch(Rectangle((xmin, ymin), xmax-xmin, ymax-ymin, facecolor='#f1f5f9', edgecolor='#64748b', lw=1.5))
    for i, o in enumerate(m['radars'], 1):
        ax.add_patch(Circle((o['x'], o['y']), o['radius'], color='#dc5656', alpha=.17))
        ax.add_patch(Circle((o['x'], o['y']), o['radius'], fill=False, color='#b54141', lw=1.4))
        ax.add_patch(Circle((o['x'], o['y']), o['planning_radius'], fill=False, color='#b54141', linestyle='--', lw=1))
        ax.text(o['x'], o['y'], '雷达 %d\n(%.2f, %.2f)' % (i, o['x'], o['y']), ha='center', va='center', fontproperties=font, color='#862f2f')
    error = next((e for e in data['events'] if e['kind'] == 'error'), None)
    reference = closest_pose(data, error['stamp']) if error else data['poses'][-1]
    before = [p for p in data['poses'] if p[0] <= reference[0]]
    after = [p for p in data['poses'] if p[0] >= reference[0]]
    ax.plot([p[1] for p in before], [p[2] for p in before], color='#2b6bc4', lw=2, label='任务期间记录轨迹')
    ax.plot([p[1] for p in after], [p[2] for p in after], color='#94a3b8', lw=1, linestyle=':', label='后续定位记录')
    for label, point, marker, color, offset in (
        ('首次定位', data['first'][1:3], 'D', '#6d50a4', (-65, -40)),
        ('比赛起点', m['start'], 's', '#23836e', (-90, 24)),
        ('比赛终点', m['goal'], '*', '#23836e', (-15, 24))):
        ax.scatter(*point, marker=marker, s=80, color=color, zorder=6)
        ax.annotate('%s (%.2f, %.2f)' % (label, *point), point, xytext=offset, textcoords='offset points',
                    fontproperties=font, fontsize=10, color=color, arrowprops=dict(arrowstyle='-', color=color))
    for i, point in enumerate(m['vias'], 1):
        ax.scatter(*point, marker='s', s=70, color='#c47d13', zorder=6)
        ax.annotate('途经点%d (%.2f, %.2f)' % (i, *point), point, xytext=(10, -25),
                    textcoords='offset points', fontproperties=font, fontsize=10, color='#99600c')
    ax.scatter(0, 0, color='#475569', s=16)
    ax.text(.05, -.08, '原点', fontproperties=font, color='#475569')
    ax.scatter(reference[1], reference[2], s=75, color='#c47d13', zorder=7)
    ax.arrow(reference[1], reference[2], .22*math.cos(reference[4]), .22*math.sin(reference[4]),
             color='#c47d13', head_width=.055, length_includes_head=True, zorder=7)
    label = '中止附近采样' if error else '最后定位'
    ax.annotate('%s (%.2f, %.2f)' % (label, reference[1], reference[2]), reference[1:3],
                xytext=(60, -38), textcoords='offset points', fontproperties=font, color='#99600c',
                arrowprops=dict(arrowstyle='-', color='#c47d13'))
    ax.set_xlim(min(xmin-.55, min(p[1] for p in data['poses'])-.3), max(xmax+.45, max(p[1] for p in data['poses'])+.3))
    ax.set_ylim(min(ymin-.55, min(p[2] for p in data['poses'])-.3), max(ymax+.45, max(p[2] for p in data['poses'])+.3))
    ax.grid(alpha=.2); ax.set_axisbelow(True)
    ax.set_xlabel('map x (m)'); ax.set_ylabel('map y (m)')
    ax.set_title('本轮定位俯视图 · 首次定位、起终点与雷达区', fontproperties=font, pad=18)
    ax.legend(prop=font, loc='upper left', fontsize=9)
    caption = '实线圈：裁判雷达半径 0.50 m    虚线圈：当前规划半径 %.2f m\n首次定位不是起飞点；中止标记取最接近报错时刻的记录，非精确触发点。' % m['radars'][0]['planning_radius']
    begin = datetime.fromtimestamp(data['poses'][0][0], SHANGHAI).strftime('%Y-%m-%d %H:%M:%S')
    end = datetime.fromtimestamp(data['poses'][-1][0], SHANGHAI).strftime('%H:%M:%S')
    fig.text(.08, .035, caption + '\n来源：' + Path(data['source']).parent.name + ' / ' + begin + '–' + end + '（北京时间）', fontproperties=font, fontsize=9, color='#475569')
    fig.subplots_adjust(bottom=.16, top=.91, left=.1, right=.96)
    output = Path(output); output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(output), facecolor=fig.get_facecolor()); plt.close(fig)
