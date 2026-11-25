"""Static checks for a LaTeX file without a TeX install: env balance, braces, table column counts, unescaped specials.

Usage: python3 tools/report/check_tex.py <file.tex> [--verbatim-width N]
Exit status 1 if a check fails. A '#' in a \\newcommand/\\newcolumntype definition is not reported.
Also checks:
- every \\includegraphics file exists (relative to the .tex file) and no path points back into
  docs/superpowers/notes/img (the report folder must be self-contained);
- every figure / figure* has a \\Description (acmart's accessibility requirement);
- for acmart: an abstract before \\maketitle, no longtable in a two-column class, no \\path or \\verb
  inside tabularx (its body is read as a macro argument), and verbatim lines no wider than one column;
- every \\cite key exists in the \\bibliography .bib files.
It is a heuristic, not a compiler: run pdflatex where one is installed."""
import os, re, sys
args = [a for a in sys.argv[1:] if not a.startswith("--")]
VERB_WIDTH = 64
if "--verbatim-width" in sys.argv:
    VERB_WIDTH = int(sys.argv[sys.argv.index("--verbatim-width") + 1])
    args = [a for a in args if a != str(VERB_WIDTH)]
TEX = args[0]
src = open(TEX).read()
errors = []
# strip comments (unescaped %) line by line, but keep verbatim blocks intact
lines = src.split("\n")
clean = []
in_verb = False
for ln in lines:
    if "\\begin{verbatim}" in ln: in_verb = True; clean.append(""); continue
    if "\\end{verbatim}" in ln: in_verb = False; clean.append(""); continue
    if in_verb: clean.append(""); continue
    clean.append(re.sub(r"(?<!\\)%.*$", "", ln))
text = "\n".join(clean)
# remove \path{...} and \url{...} contents (verbatim-like)
text_nopath = re.sub(r"\\(path|url)\{[^{}]*\}", r"\\\1{X}", text)
# 1. begin/end balance with a stack
stack = []
for m in re.finditer(r"\\(begin|end)\{([^}]+)\}", text_nopath):
    kind, env = m.groups()
    line = text_nopath[:m.start()].count("\n") + 1
    if kind == "begin": stack.append((env, line))
    else:
        if not stack or stack[-1][0] != env:
            errors.append(f"line {line}: \\end{{{env}}} does not match {stack[-1] if stack else None}")
        else: stack.pop()
if stack: errors.append(f"unclosed: {stack}")
# 2. brace balance (ignoring escaped braces)
depth = 0
for i, ch in enumerate(re.sub(r"\\[{}]", "", text_nopath)):
    if ch == "{": depth += 1
    elif ch == "}":
        depth -= 1
        if depth < 0: errors.append(f"negative brace depth near char {i}"); depth = 0
if depth: errors.append(f"brace depth at end: {depth}")
# 3. unescaped specials outside math/path: _ # & (outside tables) $ balance
for n, ln in enumerate(text_nopath.split("\n"), 1):
    t = re.sub(r"\$[^$]*\$", "", ln)  # drop inline math
    if re.search(r"(?<!\\)_", t): errors.append(f"line {n}: unescaped _ : {ln.strip()[:100]}")
    if re.search(r"(?<!\\)#", ln) and "newcolumntype" not in ln and "newcommand" not in ln: errors.append(f"line {n}: unescaped # : {ln.strip()[:100]}")
    if ln.count("$") % 2 and "\\$" not in ln: errors.append(f"line {n}: odd number of $ : {ln.strip()[:100]}")
    if re.search(r"[^\x00-\x7f]", ln): errors.append(f"line {n}: non-ASCII char: {ln.strip()[:100]}")
# 4. table column counts
def count_cols(spec):
    spec = re.sub(r"@\{[^}]*\}", "", spec)
    spec = re.sub(r">\{(?:[^{}]|\{[^{}]*\})*\}", "", spec)
    spec = re.sub(r"<\{(?:[^{}]|\{[^{}]*\})*\}", "", spec)
    spec = re.sub(r"[pmb]\{[^}]*\}", "P", spec)
    spec = re.sub(r"C\{[^}]*\}", "P", spec)
    return len(re.findall(r"[lcrXLP]", spec))
envre = re.compile(r"\\begin\{(tabularx|tabular|longtable)\}(\{\\(?:textwidth|columnwidth|linewidth)\})?\{((?:[^{}]|\{(?:[^{}]|\{[^{}]*\})*\})*)\}(.*?)\\end\{\1\}", re.S)
for m in envre.finditer(text_nopath):
    env, _, spec, body = m.groups()
    ncol = count_cols(spec)
    line0 = text_nopath[:m.start()].count("\n") + 1
    body = re.sub(r"\\caption\{.*?\}\\label\{[^}]*\}\\\\", "", body, flags=re.S)
    rows = re.split(r"\\\\", body)
    for r in rows:
        r2 = re.sub(r"\\(toprule|midrule|bottomrule|endfirsthead|endhead|endfoot|endlastfoot|hline)", "", r).strip()
        if not r2: continue
        # multicolumn adjustments
        cells = 1 + len(re.findall(r"(?<!\\)&", r2))
        for mc in re.finditer(r"\\multicolumn\{(\d+)\}", r2):
            cells += int(mc.group(1)) - 1
        if cells != ncol:
            errors.append(f"{env} at line {line0}: {cells} cells vs {ncol} cols: {r2[:90]!r}")
    print(f"{env:9s} line {line0:4d}: {ncol} columns, {sum(1 for r in rows if r.strip())} row-chunks checked")

# 5. figures: files exist, no path back into the notes, a \Description per figure
base = os.path.dirname(os.path.abspath(TEX))
for m in re.finditer(r"\\includegraphics(?:\[[^\]]*\])?\{([^}]+)\}", text):
    path = m.group(1)
    if "superpowers/notes/img" in path:
        errors.append(f"figure path points outside the report folder: {path}")
    cands = [path] if os.path.splitext(path)[1] else [path + e for e in (".pdf", ".png", ".jpg", ".jpeg")]
    if not any(os.path.exists(os.path.join(base, c)) for c in cands):
        errors.append(f"figure file not found: {path}")
for m in re.finditer(r"\\begin\{(figure\*?)\}(.*?)\\end\{\1\}", text, re.S):
    if "\\includegraphics" in m.group(2) and "\\Description" not in m.group(2):
        errors.append(f"{m.group(1)} at line {text[:m.start()].count(chr(10)) + 1} has no \\Description")
# 6. acmart / two-column specifics
cls = re.search(r"\\documentclass(?:\[([^\]]*)\])?\{([^}]+)\}", text)
opts, klass = (cls.group(1) or "", cls.group(2)) if cls else ("", "")
twocol = "twocolumn" in opts or (klass == "acmart" and re.search(r"sigconf|sigplan|sigchi", opts))
if klass == "acmart":
    ia, im = text.find("\\begin{abstract}"), text.find("\\maketitle")
    if ia < 0 or im < 0 or ia > im:
        errors.append("acmart: the abstract must come before \\maketitle")
if twocol:
    if "\\begin{longtable}" in text:
        errors.append("longtable does not work in a two-column layout")
    in_verb = False
    for n, ln in enumerate(src.split("\n"), 1):
        if "\\begin{verbatim}" in ln: in_verb = True; continue
        if "\\end{verbatim}" in ln: in_verb = False; continue
        if in_verb and len(ln) > VERB_WIDTH:
            errors.append(f"line {n}: verbatim line of {len(ln)} chars may overflow one column (limit {VERB_WIDTH})")
for m in re.finditer(r"\\begin\{tabularx\}(.*?)\\end\{tabularx\}", text, re.S):
    if re.search(r"\\(path|verb)\b", m.group(1)):
        errors.append(f"\\path or \\verb inside tabularx at line {text[:m.start()].count(chr(10)) + 1}")
# 7. citations against the .bib files
bibs = re.findall(r"\\bibliography\{([^}]+)\}", text)
keys = set()
for b in ",".join(bibs).split(","):
    b = b.strip()
    if not b: continue
    f = os.path.join(base, b if b.endswith(".bib") else b + ".bib")
    if not os.path.exists(f):
        errors.append(f"bibliography file not found: {f}")
        continue
    keys |= set(re.findall(r"@\w+\{([^,\s]+),", open(f).read()))
for m in re.finditer(r"\\cite[pt]?\*?(?:\[[^\]]*\])?\{([^}]+)\}", text):
    for k in m.group(1).split(","):
        if bibs and k.strip() not in keys:
            errors.append(f"citation key not in the .bib files: {k.strip()}")
print("ERRORS:" if errors else "No errors found.")
for e in errors: print("  " + e)
sys.exit(1 if errors else 0)
