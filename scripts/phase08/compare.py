"""Phase 8.3. Join frozen visual replies to replay evidence offline, without model imports."""

import argparse
from base64 import b64encode
from hashlib import sha256
from html import escape
import json
from pathlib import Path
from tempfile import mkdtemp

FRAMES = ('initial.png', 'current.png')
LABELS = {'match': '一致', 'false_positive': '误报完成', 'false_negative': '漏报完成',
          'unknown': '不确定', 'call_error': '调用错误', 'parse_error': '解析错误',
          'unaligned': '未对齐'}
VERDICTS = {'completed': '已完成', 'not_completed': '未完成', 'unknown': '不确定'}


def classify(reply, success, aligned):
    if not aligned:
        return 'unaligned'
    if reply['error']:
        return 'parse_error' if reply['error']['stage'] == 'parse' else 'call_error'
    parsed = reply['parsed']
    if not parsed or parsed['verdict'] not in VERDICTS or json.loads(reply['raw']) != parsed:
        return 'parse_error'
    if parsed['verdict'] == 'unknown':
        return 'unknown'
    if (parsed['verdict'] == 'completed') == success:
        return 'match'
    return 'false_negative' if success else 'false_positive'


def compare(samples, blind):
    # Load the existing blind run in full before opening the environment manifest.
    replies = {p.stem: json.loads(p.read_text()) for p in blind.glob('*.json') if p.stem.isdigit()}
    audit = json.loads((samples / 'alignment.json').read_text())
    if not replies or replies.keys() != {s['sample'] for s in audit['samples']}:
        raise ValueError('Sample IDs and saved replies do not match')
    rows = []
    for s in audit['samples']:
        key = s['sample']
        reply = replies[key]
        hashes = [sha256((samples / key / f).read_bytes()).hexdigest() for f in FRAMES]
        aligned = (s['aligned'] and all(s['checks'].values()) and reply['sample'] == key
                   and hashes == reply['sha256'] == [s['png_sha256'][f] for f in FRAMES]
                   and s['step'] == s['replay_step']
                   and s['report_success'] is s['replay_success'] and type(s['replay_success']) is bool)
        outcome = classify(reply, s['replay_success'], aligned)
        rows.append(dict(sample=key, source=s['source'], step=s['step'], vision=reply,
                         aligned=aligned, environment_success=s['replay_success'] if aligned else None,
                         contact=s['bowl_plate_contact'], height_ok=s['bowl_above'],
                         xy_mm=s['bowl_plate_xy_mm'], outcome=outcome))
    totals = {k: sum(r['outcome'] == k for r in rows) for k in LABELS}
    return dict(samples=samples.name, blind=blind.name, totals=totals, rows=rows)


def card(samples, row):
    reply, outcome = row['vision'], row['outcome']
    parsed = reply['parsed'] or {}
    verdict = VERDICTS.get(parsed.get('verdict'), '无有效判断')
    evidence = parsed.get('evidence') or str(reply['error'] or '无有效回复')
    frames = []
    for name, alt in zip(FRAMES, ('初始画面', '当前画面')):
        png = (samples / row['sample'] / name).read_bytes()
        frames.append(f'<img class="{name[:-4]}" alt="{alt}" src="data:image/png;base64,{b64encode(png).decode()}">')
    actual = '已完成' if row['environment_success'] else '未完成'
    contact = '已接触' if row['contact'] else '未接触'
    height = '高度满足' if row['height_ok'] else '高度不满足'
    physical = (f'LIBERO　{actual}<br>{contact} · {height} · 水平中心距 <b>{row["xy_mm"]:.2f} mm</b>'
                if row['aligned'] else '图片或环境记录未对齐，排除在判对和判错之外。')
    return f"""<article>
      <header><b>{escape(row['source'].split('/')[-2] + '/' + row['source'].split('/')[-1])}</b>
      <span>第 {row['step']} 步</span></header>
      <div class="frames">{''.join(frames)}</div>
      <section><small>{escape(reply.get('model') or reply['requested_model'])} · {reply['elapsed_s']:.2f} s</small>
      <h2>模型判断　{verdict}</h2><p>{escape(evidence)}</p></section>
      <aside class="truth {outcome}"><strong>{LABELS[outcome]}</strong><p>{physical}</p></aside>
      <details><summary>原始回答与记录来源</summary><pre>{escape(reply['raw'] or '无回复')}</pre>
      <small>{escape(row['source'])}<br>{escape(reply.get('thread_id',''))}</small></details>
    </article>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=Path, required=True)
    parser.add_argument('--blind', type=Path, required=True)
    args = parser.parse_args()
    report = compare(args.samples, args.blind)
    cards = ''.join(card(args.samples, r) for r in report['rows'])
    counts = ''.join(f'<span>{LABELS[k]} <b>{n}</b></span>' for k, n in report['totals'].items())
    page = Path(__file__).with_name('compare.html').read_text().replace('<!--counts-->', counts)
    out = Path(mkdtemp(prefix='compare-', dir=args.samples.parent))
    (out / 'index.html').write_text(page.replace('<!--cards-->', cards))
    (out / 'comparison.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print('OUTPUT', out.resolve())
    for r in report['rows']:
        print(r['source'], r['step'], r['environment_success'], r['outcome'])
    print(report['totals'])


if __name__ == '__main__':
    main()
