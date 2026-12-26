# Notebooks in your browser (beta)

These notebooks run entirely in your browser: Python here is [Pyodide](https://pyodide.org), Python compiled to
WebAssembly. Nothing is installed on your computer, and you don't need an account. The first notebook takes a few
seconds longer while your browser downloads Python and NumPy, SciPy and Matplotlib (about 55 MB in all with the course files, cached afterwards).

Open a notebook in `notebooks/` and choose **Run → Run All Cells**.

**What's different from a real install**
- **toppra-lite.** The `toppra` library can't be installed in a browser, so time parameterization uses
  `parameterization/toppra_lite`: the course's own small pure-NumPy port of the same TOPP-RA algorithm. The tests
  check it against the real toppra to within 1e-5. It's a teaching port, not a replacement: install toppra for real
  work.
- **No OMPL and no 3D viewer.** The notebooks use the course's from-scratch planners, so none of them needs OMPL.
  (Chapter 11's notebook has two OMPL cells; they skip themselves here.) The 3D viewer's demos are install-only.
- **Two notebooks aren't here.** `08_timing_comparison` uses the real toppra's solver internals, which the teaching
  port doesn't have, and `09_ruckig_vs_toppra` is about Ruckig, which has no browser build. Run them in Google Colab
  (the badge on each chapter page) or after `pip install -e ".[all]"`.
- **Your edits stay in this browser** (its local storage). Download a notebook to keep it.
- **Where Python comes from:** this site. Pyodide and every package these notebooks load are served from here, at the
  version this build pins; nothing is requested from any other server (`tools/build_lite.py` says how).

Course: https://autonomics-labs.github.io/arm-planning-is-not-magic/
