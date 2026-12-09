"""The course's one plot palette: Okabe & Ito's colour-blind-safe set, in the roles the site's widgets give it.

The widgets (``web/src/widgets/page-theme.ts``'s ``WIDGET_PALETTE`` and the planner stepper) and the figures that
stand in for them (``tools/make_figures.py``) use the same colour for the same thing, so a reader who learns
"start is green, the goal is the yellow star" on one page can rely on it on the next. A test holds the hex values
here to the widgets' own.

It is an internal helper for the course's figures and notebooks, not a supported API.

Plain strings with no imports, so a notebook can use them cheaply::

    from visualization.palette import C_START, C_GOAL, C_OBS_FILL, C_OBS_ALPHA
    ax.scatter(*q_start, c=C_START, ec="black")
    ax.scatter(*q_goal, c=C_GOAL, ec="black", marker="*", s=200)
"""

# Okabe & Ito (2008), "Color Universal Design": eight colours that stay apart for the common colour-vision deficiencies.
BLUE = "#0072B2"
ORANGE = "#E69F00"
GREEN = "#009E73"
VERMILLION = "#D55E00"
SKY = "#56B4E9"
PURPLE = "#CC79A7"
YELLOW = "#F0E442"
BLACK = "#000000"
GREY = "#64748B"                # the widgets' slate (--ps-raw, and --w-grid's colour), for raw and baseline curves

# Roles: what each colour means, wherever it is drawn.
C_START = GREEN                 # a start configuration (a circle), as in the planner stepper
C_GOAL = YELLOW                 # a goal (a star with a black edge), as in the planner stepper
C_OBS_FILL = VERMILLION         # obstacles and C_obs (--w-hit) ...
C_OBS_EDGE = "#A54700"          # ... their outline (--w-hit-text)
C_OBS_ALPHA = 0.28              # C_obs fill opacity, as the widgets draw it (rgba(213, 94, 0, 0.2824))
C_HIT = VERMILLION              # in collision, or a limit broken (--w-hit)
C_MAIN = BLUE                   # the method a figure teaches, a free configuration, the tree from the start (--w-accent)
C_ALT = ORANGE                  # what it is compared with, the tree from the goal (the stepper's goal tree)
C_OK = GREEN                    # an allowed region, or the fix (--w-ok)
C_PATH = BLACK                  # the path a planner returns (the stepper's path)
C_RAW = GREY                    # the raw input, or a baseline
C_LIMIT = BLACK                 # a limit or threshold line (dotted)

# Text drawn in a colour (an axis label, a note beside its curve) needs 4.5:1 on white (WCAG 1.4.3). Vermillion (3.9:1)
# and orange (2.3:1) fall short as text, so text in those roles takes the widgets' darker text shades.
T_HIT = C_OBS_EDGE              # text for C_HIT: --w-hit-text, 6.0:1
T_ALT = "#8A6100"               # text for C_ALT: the widgets' dark yellow (--je-limit, --rt-mid), 5.5:1

SERIES = (BLUE, ORANGE, GREEN, VERMILLION, SKY, PURPLE, BLACK, GREY)   # several of a kind; yellow stays the goal's
JOINTS = (BLUE, PURPLE, SKY)    # joints 0, 1, 2 side by side (with -, --, -.): 0 and 1 as the phase-plane widget
