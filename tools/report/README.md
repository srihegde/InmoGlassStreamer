# Report tools

Scripts behind the numbers marked [C] in `docs/report/2026-11-21-evaluation-report.tex`. They read phone
run folders (format: `tools/replay/RUN_FOLDER.md`) and print one JSON object per folder (JSON Lines).
Run them from the repository root with the replay venv (`tools/replay/README.md`, *Setup*):

```sh
# Part A streaming KPIs: delivery, throughput, bitrate, jitter and stalls, sensor-to-phone latency and its
# split, ping RTT, decode time, glasses and phone load, IMU rate
tools/replay/.venv/bin/python tools/report/part_a_kpis.py ~/captures/<runId> [...] --out part_a_kpis.jsonl

# Tracker state shares (TRACKING % of tracked and of received frames), map ids, trackMs mean/p95
tools/replay/.venv/bin/python tools/report/pose_states.py ~/captures/<runId> [...] --out pose_states.jsonl

# The report's plots (docs/report/figures/fig-*.pdf). Needs matplotlib, which the replay venv doesn't have:
#   python3 -m venv /tmp/plotenv && /tmp/plotenv/bin/pip install matplotlib numpy
# Part A, tracking-state, scale and send plots are computed from the run and send folders (default ~/captures and the
# P3 session logs); the dataset-scored Part B plots use the values in the results notes. --png also writes previews.
/tmp/plotenv/bin/python tools/report/make_figures.py [--captures ~/captures] [--out docs/report/figures] [--png]

# Static LaTeX checks when no TeX is installed: \begin/\end and brace balance, cells per table row,
# unescaped _ # $ and non-ASCII characters, figure files and \Description, abstract before \maketitle,
# no longtable or over-wide verbatim in two columns, \cite keys in the .bib. Exit status 1 on a problem.
python3 tools/report/check_tex.py docs/report/2026-11-21-evaluation-report.tex
```

Notes:
- `part_a_kpis.py` imports `tools/replay/streamwire.py` itself, so it needs no path argument.
- A replay from the Mac (`"input": "mac"`) has no glasses clock, FrameTiming or (for dataset streams)
  GlassesStats. Latency, RTT and glasses figures are then null, and so are "expected frames" and
  "delivered %", because a dataset's frame times are irregular. A replay of a glasses `stream.bin` carries
  that capture's original GlassesStats: they describe the original capture, not the replay.
- Validate a folder first: `tools/replay/.venv/bin/python tools/replay/validate_run.py <folder>`.
- The report (`docs/report/`) uses ACM's `acmart` class in `sigconf` layout. The folder is self-contained:
  `acmart.cls`, `ACM-Reference-Format.bst`, `references.bib` and `figures/` sit next to the `.tex`. Build it with
  `pdflatex`, `bibtex`, `pdflatex`, `pdflatex` from inside `docs/report/` (or upload the folder to Overleaf).
- The outputs used for the report, and the run folders that existed only in a temporary job folder, are in
  `~/captures/analysis-2026-11/` (kept out of git).
