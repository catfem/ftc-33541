"""
Reads what the robot code really calls: the compiled classes (javap, so lambdas and method references count too) and, from the
sources, what each class and function is for (its comment). Used by codemap.py.
"""
import os, re, subprocess, sys
from collections import defaultdict

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
SOURCES = os.path.join(ROOT, 'TeamCode', 'src', 'main', 'java')
CLASSES = os.path.join(ROOT, 'TeamCode', 'build', 'intermediates', 'javac', 'debug', 'compileDebugJavaWithJavac', 'classes')
PACKAGE = 'org/firstinspires/ftc/teamcode/'


def javap():
    for home in (os.environ.get('JAVA_HOME', ''), r'C:\Program Files\Android\Android Studio\jbr', '/Applications/Android Studio.app/Contents/jbr/Contents/Home'):
        for name in ('javap.exe', 'javap'):
            if home and os.path.exists(os.path.join(home, 'bin', name)): return os.path.join(home, 'bin', name)
    return 'javap'


def short(name):
    """org/.../control/DriveAssist$1 -> DriveAssist (an inner class belongs to its file), None: not our code."""
    return name[len(PACKAGE):].split('/')[-1].split('$')[0] if name.startswith(PACKAGE) else None


def bytecode():
    """-> calls {(class, function): {(class, function)}}, reads {(class, function): {constant}}"""
    files = []
    for folder, _, names in os.walk(os.path.join(CLASSES, *PACKAGE.strip('/').split('/'))):
        files += [os.path.join(folder, n) for n in names if n.endswith('.class') and n not in ('R.class', 'BuildConfig.class') and not n.startswith('R$')]
    if not files: sys.exit('No compiled classes: run "gradlew.bat :TeamCode:assembleDebug" first.')
    calls, reads, parents = defaultdict(set), defaultdict(set), defaultdict(set)
    for i in range(0, len(files), 60):                                   # Windows: a command line is 32 KB at most
        text = subprocess.run([javap(), '-v', '-p'] + files[i:i + 60], capture_output=True, encoding='utf8', errors='replace').stdout
        for part in re.split(r'(?m)^Classfile ', text)[1:]: one_class(part, calls, reads, parents)
    inherit(calls, parents)
    for _ in range(4):                                                   # what a lambda calls, the function around it calls
        for (cls, name) in [k for k in calls if k[1].startswith(('lambda$', 'access$'))]:
            for k in list(calls):
                if (cls, name) in calls[k] and k != (cls, name): calls[k] |= calls[(cls, name)]; reads[k] |= reads[(cls, name)]
    hidden = lambda k: k[1].startswith(('lambda$', 'access$', '$'))
    clean = {k: {c for c in v if not hidden(c) and c != k} for k, v in calls.items() if not hidden(k)}
    return clean, {k: v for k, v in reads.items() if not hidden(k)}


def inherit(calls, parents):
    """A call through a base class arrives in the classes that carry it out; a function that is only inherited is the base class's."""
    def up(c, seen=()): return [p for q in parents.get(c, ()) if q not in seen for p in [q] + up(q, seen + (c,))]
    for k in list(calls):
        calls[k] = {next(((p, fn) for p in [c] + up(c) if (p, fn) in calls), (c, fn)) for c, fn in calls[k]}
    for (c, fn) in list(calls):
        for p in up(c):
            if (p, fn) in calls and p != c and fn not in (p, '(start values)'): calls[(p, fn)].add((c, fn))
    for k in list(calls): calls[k] = {t for t in calls[k] if t in calls}            # the rest is the SDK's


def one_class(part, calls, reads, parents):
    full = re.search(r'(?m)^  this_class: #\d+\s+// (\S+)', part).group(1).strip('"')
    cls = short(full)
    boots = part.split('\nBootstrapMethods:')[1] if '\nBootstrapMethods:' in part else ''
    refs = {int(n): re.findall(r'REF_\w+ (\S+?)\.("?[\w$<>]+"?):', body) for n, body in re.findall(r'(?ms)^  (\d+): (.*?)(?=^  \d+: |\Z)', boots)}
    refs = {n: [r for r in found if r[0].startswith(PACKAGE)] for n, found in refs.items()}
    head = re.search(r'(?m)^(?:public |final |abstract |static )*(?:class|enum|interface) \S+(.*)$', part)
    for base in re.findall(r'org\.firstinspires\.ftc\.teamcode\.[\w.$]+', head.group(1)) if head else []:
        if short(base.replace('.', '/')) != cls: parents[cls].add(short(base.replace('.', '/')))
    enum, name = head is not None and 'java.lang.Enum' in head.group(1), None
    simple = full.split('/')[-1].split('$')[-1]
    for line in part.split('\n'):
        head = re.match(r'^  (?! )(?!#)(.*?)([\w$.]+)\(.*\).*;$', line)
        if head and '//' not in line:
            name = head.group(2).split('.')[-1].split('$')[-1] if head.group(2).replace('.', '/').endswith(full) or head.group(2).split('.')[-1] == full.split('/')[-1] else head.group(2)
            if name == simple: name = cls if simple == cls else simple
            if enum and name in ('values', 'valueOf'): name = '$' + name
            calls[(cls, name)]
            continue
        if line.startswith('  static {}'): name = '(start values)'; calls[(cls, name)]; continue
        m = re.search(r'invoke(\w+)\s+#\d+(?:,\s+\d+)?\s+// (?:Interface)?Method (?:(\S+?)\.)?("<init>"|[\w$]+):', line)
        if m and name:
            target, fn = m.group(2) or full, m.group(3).strip('"')
            t = short(target)
            if t: calls[(cls, name)].add((t, target.split('/')[-1].split('$')[-1] if fn == '<init>' and not target.split('$')[-1].isdigit() else fn))
            continue
        m = re.search(r'invokedynamic\s+#\d+,\s+\d+\s+// InvokeDynamic #(\d+):', line)
        if m and name:
            for target, fn in refs.get(int(m.group(1)), []):
                calls[(cls, name)].add((short(target), short(target) if '<init>' in fn else fn.strip('"')))
            continue
        m = re.search(r'getstatic\s+#\d+\s+// Field ' + PACKAGE + r'RobotConstants\.(\w+):', line)
        if m and name: reads[(cls, name)].add(m.group(1))


def sentence(comment):
    """The first sentence of a comment."""
    text = ' '.join(l.strip().lstrip('*').strip() for l in re.sub(r'^/\*\*?|\*/$', '', comment.strip()).split('\n'))
    text = re.sub(r'\{@\w+ ([^}]*)\}', r'\1', re.sub(r'@(param|return)\s+', '', text)).strip()
    m = re.match(r'(.*?[.!?:])(\s+[A-Z(<"@]|\s*$)', text)
    return (m.group(1) if m else text).strip().rstrip(':')


def sources():
    """-> classes {name: {file, package, lines, doc, functions: [{name, line, args, doc, public}]}}"""
    classes = {}
    for folder, _, names in os.walk(SOURCES):
        for n in sorted(names):
            if not n.endswith('.java'): continue
            path = os.path.join(folder, n)
            text = open(path, encoding='utf8').read().replace('\r\n', '\n')
            cls, rel = n[:-5], os.path.relpath(path, ROOT).replace('\\', '/')
            package = rel.split('/teamcode/')[1].rsplit('/', 1)[0] if '/' in rel.split('/teamcode/')[1] else ''
            head = re.search(r'(?s)(/\*\*(?:(?!\*/).)*\*/)\s*(?:@\w+(?:\([^)]*\))?\s*)*(?:public |final |abstract )*(?:class|enum|interface) ' + cls + r'\b', text)
            shown = None if re.search(r'(?m)^@Disabled\b', text) else re.search(r'(?m)^@(?:TeleOp|Autonomous)\(name\s*=\s*(?:"([^"]+)"|([\w.]+))', text)
            info = dict(file=rel, package=package, lines=text.count('\n') + 1, doc=sentence(head.group(1)) if head else '', opmode=(shown.group(1) or shown.group(2)) if shown else '', functions=[])
            # a declaration: at most three levels deep, "{" or ";" after its arguments, not a call or a control word
            form = re.compile(r'(?m)^( {4}| {8}| {12})((?:@\w+(?:\([^)]*\))? +)*(?:(?:public|protected|private|static|final|abstract|synchronized|default) +)*(?:<[^>]+> +)?)'
                              r'((?!return\b|new\b|else\b|throw\b|case\b)[\w<>\[\], .?]+? +)?(\w+)\(([^;{}]*?)\)\s*(?:throws [\w, .]+?)?\s*[{;]')
            for m in form.finditer(text):
                name, kind = m.group(4), (m.group(3) or '').strip()
                if name in ('if', 'for', 'while', 'switch', 'catch', 'synchronized', 'return', 'super', 'this') or not kind and not re.match('[A-Z]', name): continue
                if not kind and text[m.end() - 1] == ';': continue
                if kind and text[m.end() - 1] == ';' and 'abstract' not in m.group(2) and 'interface ' not in text: continue
                before = text[:m.start()].rstrip()
                doc = ''
                if before.endswith('*/') and '/**' in before: doc = sentence(before[before.rfind('/**'):])
                args = [re.sub(r'\s+', ' ', a).strip().split(' ')[-1] for a in re.sub(r'<[^>]*>', '', m.group(5)).split(',') if a.strip()]
                info['functions'].append(dict(name=name, line=text.count('\n', 0, m.start(4)) + 1, args=args, doc=doc, public='private' not in m.group(2)))
            classes[cls] = info
    for i in classes.values():                                           # a name written as a constant: @TeleOp(name = WebDrive.OPMODE)
        if re.fullmatch(r'\w+\.\w+', i['opmode']):
            cls, name = i['opmode'].split('.')
            i['opmode'] = re.search(r'\bString ' + name + r'\s*=\s*"([^"]+)"', open(os.path.join(ROOT, classes[cls]['file']), encoding='utf8').read()).group(1)
    return classes


if __name__ == '__main__':
    calls, reads = bytecode()
    src = sources()
    known = {(c, f['name']) for c, i in src.items() for f in i['functions']}
    print(len(src), 'classes,', sum(len(i['functions']) for i in src.values()), 'functions in the sources,', len(calls), 'in the bytecode,', sum(len(v) for v in calls.values()), 'calls')
    print('in the bytecode only:', sorted(k for k in calls if k not in known and k[1] != '(start values)' and k[1] not in src)[:60])
    print('in the sources only:', sorted(k for k in known if k not in calls)[:60])
    print('called, not known:', sorted({c for v in calls.values() for c in v} - set(calls))[:40])
