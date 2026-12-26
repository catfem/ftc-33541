"""
CODE-MAP-33541.md and tools/codemap/code-map.html: what the robot can do, every function, and what calls what.
    gradlew.bat :TeamCode:assembleDebug        (it reads the compiled classes)
    python tools/codemap/codemap.py            [--page <folder>: also the page with its data beside it]
Run it again after a change. It stops if features.py names a function that is gone or that its program doesn't reach any more.
"""
import json, os, sys
from collections import defaultdict

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import extract
from features import FEATURES, GROUPS, LOOP, VERSION

HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    src = extract.sources()
    calls, reads = extract.bytecode()
    group = {c: g for g, _, names in GROUPS for c in names.split()}
    wrong = [f'features.py puts {c} in a group, but it is gone' for c in group if c not in src] + [f'{c} is in no group of features.py' for c in src if c not in group]
    # one entry per name: overloads are one function here
    functions = {}
    for c, i in src.items():
        for f in i['functions']:
            k = (c, f['name'])
            if k not in calls: continue
            if k not in functions: functions[k] = dict(f)
            elif f['doc'] and not functions[k]['doc']: functions[k].update(doc=f['doc'])
    for k in calls:
        if k[1] == '(start values)' or k in functions or k[0] not in src: continue
        if k[1][:1].isupper() or k[1].isdigit(): continue                 # inner classes without their own constructor
        functions[k] = dict(name=k[1], line=1, args=[], doc='', public=True)
    links = {k: sorted(t for t in calls[k] if t in functions) for k in functions}
    # the start values of a class (static fields) and inner classes: who uses them is still worth knowing
    callers = defaultdict(set)
    for k, v in links.items():
        for t in v: callers[t].add(k)

    def reach(start):
        seen, todo = set(), [start]
        while todo:
            k = todo.pop()
            if k in seen: continue
            seen.add(k)
            todo += calls.get(k, ())
        return seen
    reached = {}
    named = lambda text: tuple(text.split('.'))
    for _, features in FEATURES:
        for name, _, _, steps, program in features:
            for s in steps:
                if named(s) not in functions: wrong.append(f'"{name}": {s} is gone')
                elif program and named(s) not in reached.setdefault(program, reach((program, 'runOpMode'))): wrong.append(f'"{name}": {program} doesn\'t reach {s}')
    for _, s, _ in LOOP:
        if named(s) not in functions: wrong.append(f'LOOP: {s} is gone')
    if wrong: sys.exit('\n'.join(wrong))

    between = defaultdict(int)
    uses, used = defaultdict(set), defaultdict(set)
    for (c, _), v in links.items():
        for t, _ in v:
            if t != c: uses[c].add(t); used[t].add(c)
            if group[t] != group[c]: between[(group[c], group[t])] += 1
    numbers = dict(features=sum(len(f) for _, f in FEATURES), classes=len(src), functions=len(functions), calls=sum(map(len, links.values())))
    markdown(src, functions, callers, uses, used, between, numbers)
    page(src, functions, links, reads, group, numbers)
    print(', '.join(f'{v} {k}' for k, v in numbers.items()))


def markdown(src, functions, callers, uses, used, between, n):
    out = []
    w = out.append
    link = lambda c: f'[`{c}`](#{c.lower()})'
    cell = lambda t: t.replace('|', '\\|').replace('\n', ' ')
    w('# Code map: FTC 33541\n')
    w(f'**{VERSION}.** What the robot can do ({n["features"]} things), and how the code behind it is connected: {n["classes"]} classes, {n["functions"]} functions, {n["calls"]} calls.')
    w('The calls are read from the compiled code, the descriptions from the comments in it. **Don\'t edit this file:** `python tools/codemap/codemap.py` writes it.\n')
    w('To click through it: open [`tools/codemap/code-map.html`](tools/codemap/code-map.html) in a browser (works without internet).\n')
    w('- [What the robot can do](#what-the-robot-can-do)\n- [One loop of TeleOp](#one-loop-of-teleop)\n- [How the parts are connected](#how-the-parts-are-connected)\n- [Every class and function](#every-class-and-function)\n')
    w('## What the robot can do\n')
    for title, features in FEATURES:
        w(f'### {title}\n\n| Function | How to use it | What it does | Goes through |\n|---|---|---|---|')
        for name, how, what, steps, _ in features: w(f'| **{cell(name)}** | {cell(how)} | {cell(what)} | {" → ".join(f"`{s}`" for s in steps)} |')
        w('')
    w('## One loop of TeleOp\n\nAbout 130 times a second on the robot: most loops take 5 to 6 ms, 7 to 8 ms on average (TeleOp logs of 26 Dec 2026, 08:08 to 08:29). In this order:\n')
    for i, (name, fn, what) in enumerate(LOOP, 1): w(f'{i}. **{name}**: `{fn}`. {what}')
    w('\n## How the parts are connected\n\nAn arrow is "calls", the number is how many calls there are in the code (5 or more).\n\n```mermaid\nflowchart LR')
    ids = {g: f'g{i}' for i, (g, _, _) in enumerate(GROUPS)}
    for g, i in ids.items():
        if g != 'Old Shooter Bot': w(f'  {i}["{g}"]')
    for (a, b), k in sorted(between.items(), key=lambda x: -x[1]):
        if k >= 5 and 'Old Shooter Bot' not in (a, b): w(f'  {ids[a]} -->|{k}| {ids[b]}')
    w('```\n\n## Every class and function\n')
    for g, about, names in GROUPS:
        w(f'### {g}\n\n{about}.\n')
        for c in names.split():
            i = src[c]
            w(f'#### {c}\n')
            w((f'**"{i["opmode"]}"** on the Driver Station. ' if i['opmode'] else '') + (i['doc'] + ' ' if i['doc'] else '') + f'[{i["file"].split("/teamcode/")[1]}]({i["file"]}), {i["lines"]} lines.\n')
            if uses[c]: w('Uses: ' + ', '.join(link(x) for x in sorted(uses[c])) + '  ')
            if used[c]: w('Used by: ' + ', '.join(link(x) for x in sorted(used[c])))
            mine = sorted((f for (k, _), f in functions.items() if k == c), key=lambda f: f['line'])
            told = [f for f in mine if f['doc']]
            if told:
                w('\n| Function | What it does | Called from |\n|---|---|---|')
                for f in told:
                    who = sorted({x if x != c else 'itself' for x, _ in callers[(c, f['name'])]})
                    w(f'| [`{f["name"]}({", ".join(f["args"])})`]({i["file"]}#L{f["line"]}) | {cell(f["doc"])} | {", ".join(who[:6]) + (" …" if len(who) > 6 else "")} |')
            rest = [f'`{f["name"]}`' for f in mine if not f['doc'] and f['name'] != c]
            if rest: w('\n' + ('Also: ' if told else 'Functions: ') + ', '.join(rest))
            w('')
    open(os.path.join(extract.ROOT, 'CODE-MAP-33541.md'), 'w', encoding='utf8', newline='\n').write('\n'.join(out).rstrip() + '\n')


def page(src, functions, links, reads, group, numbers):
    keys = sorted(functions, key=lambda k: (k[0], functions[k]['line'], k[1]))
    at = {k: i for i, k in enumerate(keys)}
    rows = [dict(kind='function', of=k[0], name=k[1], args=functions[k]['args'], line=functions[k]['line'], doc=functions[k]['doc'],
                 calls=[at[t] for t in links[k]], numbers=sorted(reads.get(k, ()))) for k in keys]
    rows += [dict(kind='class', name=c, group=group[c], file=i['file'], lines=i['lines'], doc=i['doc'], opmode=i['opmode']) for c, i in sorted(src.items())]
    rows += [dict(kind='group', name=g, about=a, classes=n.split()) for g, a, n in GROUPS]
    rows += [dict(kind='feature', group=t, name=n, how=h, what=w, steps=s) for t, f in FEATURES for n, h, w, s, _ in f]
    data = '[\n' + ',\n'.join(json.dumps(r, ensure_ascii=False, separators=(',', ':')) for r in rows) + '\n]'
    text = open(os.path.join(HERE, 'page.html'), encoding='utf8').read()
    for k, v in numbers.items(): text = text.replace('{{' + k + '}}', f'{v:,}')
    text = text.replace('{{version}}', VERSION)
    mark = '<!--DATA-->'
    assert text.count(mark) == 1
    inline = text.replace(mark, '<script type="application/json" id="data">' + data.replace('<', '\\u003c') + '</script>')
    open(os.path.join(HERE, 'code-map.html'), 'w', encoding='utf8', newline='\n').write(inline)
    if '--page' in sys.argv:
        folder = sys.argv[sys.argv.index('--page') + 1]
        os.makedirs(folder, exist_ok=True)
        open(os.path.join(folder, 'index.html'), 'w', encoding='utf8', newline='\n').write(text.replace(mark, ''))
        open(os.path.join(folder, 'code-map.json'), 'w', encoding='utf8', newline='\n').write(data)


if __name__ == '__main__': main()
