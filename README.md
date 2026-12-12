# Robot Barista ☕🤖

A robot arm takes a spoken coffee order, works out the recipe with logic rules,
**makes the drink** by visiting the espresso machine, milk, kettle, syrup and so on,
and then serves it at the right table, without knocking anything over.
Every move is planned with **A\*** and **RRT**, and the two are compared.

```
"a latte with vanilla syrup for table two"
   │ voice.py        speech → text (Vosk, offline)                 or just type it
   ▼
ordered(latte). wants(syrup). at_table(2).   present(milk_jug). present(kettle). ...
   │ order_logic.py  Prolog rules (barista_rules.pl)                #ailogic
   ▼
task([cup_stack, espresso_machine, milk_jug, syrup], table_2)
   │ route.py        one move per stop: HOME → cup → stations → table → HOME
   │ kinematics.py   stop (x, y) → joint angles (IK)                #robotics
   │ cspace.py       obstacles → C-space map                        #robotics
   │ planners.py     A* and RRT for each move                       #search
   ▼
motion.py  plays it in PyBullet: grab a cup, pour each ingredient, serve, go home
```

---

## 1. Install (Mac, one time)

You have Anaconda, so the easiest way is a conda environment.
`conda-forge` has a ready-made PyBullet for Apple Silicon, so nothing has to compile.

```bash
cd path/to/robot-barista
conda create -n barista -c conda-forge python=3.11 pybullet numpy matplotlib pillow -y
conda activate barista
```

Check it worked:

```bash
python kinematics.py        # prints a few FK → IK round trips
python order_logic.py       # shows how 6 example orders are understood
```

**Optional extras** (the project runs without them):

| Extra | Install | Without it |
|---|---|---|
| Real Prolog for the rules | `brew install swi-prolog` then `pip install pyswip` | a Python copy of the same rules is used |
| Voice ordering | `pip install vosk sounddevice`, then download **vosk-model-small-en-us-0.15** from https://alphacephei.com/vosk/models, unzip it, and rename the folder to `vosk-model` inside this project folder | you type the order |
| MP4 videos | `brew install ffmpeg` | `record_video.py` makes a GIF instead |

The first time you use the microphone, macOS will ask to let Terminal (or VS Code) use it. Say yes.

## 2. Run

```bash
python run_barista.py                      # opens the 3D window, type orders
python run_barista.py --voice              # speak orders instead
python run_barista.py --layout cramped     # layouts: tidy, classic, cramped, no_milk, random:7
python run_barista.py --animate rrt        # play the RRT plan instead of A* (or: both)
python experiments.py                      # the comparison for the report (~6 min)
python record_video.py                     # saves results/barista_demo.mp4 for your slides (~15 min)
```

Try these orders:

| Order | What happens |
|---|---|
| `a latte with vanilla syrup for table two` | cup → espresso → milk → syrup → table 2 |
| `tea with sugar for table one` | cup → pantry (tea bag) → kettle → sugar → table 1 |
| `hot chocolate for table three` | cup → pantry (cocoa) → milk → table 3 |
| `an americano for table two` | cup → espresso → hot water → table 2 |
| `one cappuccino to table one` | refused: not on the menu |
| `latte for table five` | refused: no table 5 |
| `--layout no_milk`, then `latte for table one` | refused: the milk jug isn't on the counter |

In the 3D window the robot starts folded at its home pose, grabs a clean cup from the
stack, visits each station (the cup dips, the ingredient pours in and the drink changes
colour), sets the drink on the table's coaster (the orange dots show the table number),
and goes home. The blue trail is the path the cup followed. After that, a matplotlib
window shows the same paths from above and in C-space. Close it to take the next order.
Type `quit` to stop. Mouse: scroll = zoom, Ctrl + drag = rotate.

### Web version (3D café in the browser)

`web/index.html` is a three.js café that **plans live in the browser**. `web/planner.js` is a JavaScript
port of the Python planning code (IK, the 2-D collision check, the 90×90 C-space grid, A*, RRT with
shortcutting, and the Python copy of the recipe rules). `node web/check_against_python.js` checks it
against the Python results in `web/routes.json` (made by `python export_web.py`). The two C-space maps
agree on 99.9% of cells, and all 252 orders give the same plan / no-plan answer.

Things to try:
- **Café tab:** open the café. Customers sit at the tables and order, and the robot makes each drink
  (grab a cup, visit each station, pour, serve). Tips depend on how long they waited.
- **Drag** the kettle, milk jug, sugar jar or syrup around the counter. The C-space map (bottom right)
  is rebuilt instantly and the robot replans. Drag one off the counter to put it on the shelf, and the
  rules refuse drinks that need it.
- **Order tab:** type or pick an order and see the facts given to the rules and the stations they chose.
- **Joints tab:** click anywhere on the counter and the arm plans a path there, or drag θ1/θ2 yourself
  (live forward kinematics, Jacobian, manipulability).
- **Plan tab:** the C-space map with A*'s explored cells or RRT's tree, the route, and a
  "Race A* vs RRT" button that plans the same drink with both and compares them.

To open it on your laptop: `cd web && python -m http.server 8000`, then visit http://localhost:8000.
It is also deployed on Vercel (static site, `vercel.json` serves the `web/` folder).

## 3. What each file does

| File | What it is | Class link |
|---|---|---|
| `barista_rules.pl` | The café knowledge base: recipes, where each ingredient is, rules | Sessions 18–21 (Prolog, pyswip), ch. 7 Horn clauses |
| `order_logic.py` | Sentence → facts → asks the Prolog rules (Python copy as backup) | |
| `voice.py` | Microphone → text with Vosk (offline) | (not a course topic; just the input) |
| `kinematics.py` | FK and IK for the 2-link arm (L1 = 0.45 m, L2 = 0.35 m) | AIMA 26.5.1, your FK/Jacobian class |
| `scene.py` | The café layouts, the arm (URDF), the stations, and `in_collision(q)` | |
| `cspace.py` | Checks every (θ1, θ2) cell → the C-space map, plus the C-space plot | AIMA 26.5.1 Figs 26.12–26.13 |
| `planners.py` | Straight-line baseline, **A\***, **RRT** (+ path shortcutting) | AIMA ch. 3, 26.5.2; Assignment 2 |
| `route.py` | Chains the moves of a whole order and picks the arm pose for each stop | |
| `motion.py` | Realistic playback: smooth speed, grab, pour, serve | |
| `decor.py` | How things look: counter, wall, machines, tables, kettle, jar, cup (looks only) | |
| `run_barista.py` | The full demo | |
| `experiments.py` | Runs every planner on every order and layout, saves CSVs + charts | |
| `record_video.py` | Records the demo to MP4/GIF | |
| `plots.py` | Workspace and comparison charts | |
| `export_web.py` | Saves Python's plans to `web/routes.json` (used to check the web planner) | |
| `web/index.html` | The three.js café (live planning, drag-and-drop, café mode) | |
| `web/planner.js` | JavaScript port of the planners and rules, used by the web page | |
| `web/check_against_python.js` | Checks the JavaScript planner against Python's results | |
| `proposal.md` | Text for the proposal form | |
| `results/` | Example output of `experiments.py` | |

## 4. Key ideas in plain words

- **The robot**: a SCARA-style arm, the kind real coffee-shop robots use. Two joints (shoulder, elbow) swing it around flat over the counter. That's the 2-link arm from class. A vertical slider at the hand lowers the gripper to pick up and set down the cup. Planning only uses the two angles, with the gripper raised.
- **Ingredients are also obstacles**: the kettle, milk jug, sugar jar and syrup bottle are stations the robot must visit *and* things it must not hit. It fills the cup at a spot just in front of each one. Move them and both the recipe route and the C-space change.
- **Looks vs. physics**: the objects are drawn with details, but for collision checking each one is a plain cylinder taller than the arm. That keeps the problem 2-D and honest.
- **Configuration (q)**: the two joint angles (θ1 shoulder, θ2 elbow). One point in C-space = one whole arm pose.
- **C-space obstacle**: all the angle pairs where the arm or the cup touches an obstacle. A round jar becomes a long curved stripe (see `results/layout_classic.png`).
- **Why objects stand at least ~0.53 m away**: anything closer than the upper arm (0.45 m) plus the elbow blocks a whole band of shoulder angles, which is a solid wall in C-space. The arm can't go round the back because of the wall behind it (that's the joint limit at ±180°).
- **A\***: chops C-space into a 90 × 90 grid and searches it. Complete and optimal *on the grid*, but it checks every cell for collisions first (8,100 checks). The good news: one map serves every move of every order.
- **RRT**: grows a random tree from the start until it reaches the goal. It only checks the poses it tries, so it needs no map, but it pays again for every move.
- **The logic part**: Prolog derives the stops from the recipe (`ingredients/2`, `source/2`), checks that each station is on the counter (`can_make/1`), and explains failures (`problem/1`). The robot never plans motion for an order it can't make.

## 5. Results from a sample run

10 layouts (4 fixed + 6 random) × 24 orders (4 drinks × with/without syrup × 3 tables).
12 orders were refused by the rules (the `no_milk` layout), leaving 228 orders of 6–7 moves each.
RRT ran 3 times per order with different random seeds.

| Planner | Moves completed | Whole orders completed | Joint motion per order (rad) | Search time per order (ms) | incl. C-space map (ms) | Nodes per order | Collision checks per order |
|---|---|---|---|---|---|---|---|
| Straight line | 0% | 0% | – | 2.5 | 2.5 | 2 | 69 |
| A\* | 98% | 91% | 13.16 | 9 | 233 | 1,368 | 8,100 |
| RRT | 98% | 89% | 13.32 | 522 | 522 | 1,052 | 11,049 |

![comparison](results/comparison.png)

The straight line never even gets from the home pose to the cup stack: the
direct joint motion swings the arm through the kettle. Your numbers will differ
a bit (timing depends on the laptop).

## 6. Ideas for the report's analysis

1. **Map once, plan many times.** For a single move RRT can be faster, but a drink needs 6–7 moves. A\*'s map is built once and reused for every move, so per order A\* is about 2× faster even including the map, and ~50× faster if the map is reused across orders. If the counter layout changed every order, the balance would shift towards RRT.
2. **Bounded rationality (#aiconcepts).** Which planner is the *rational* choice depends on what computation costs, not just on path quality. Use the numbers above to argue when "good enough, fast" beats "optimal".
3. **Optimal isn't quite optimal.** A\* is optimal only on the grid. It moves in 8 directions, so its paths are staircase-shaped (see the zig-zag in `results/layout_classic.png`), and RRT with shortcutting is sometimes shorter.
4. **Why do some orders fail?** Look in `orders.csv` for failures. A\* fails when a gap is narrower than one grid cell (try `--res 180`), RRT when it runs out of nodes (`max_nodes`). Relate this to "resolution completeness" vs. "probabilistic completeness" in AIMA 26.5.2.
5. **Grid resolution.** Run `python experiments.py --res 45` and `--res 180` and compare success, path length and map cost.
6. **Dimensions.** A grid for a 7-joint arm would need 90⁷ cells. That's why real robots use sampling (RRT/PRM).
7. **Logic as a filter.** The rules reject impossible orders before any motion planning happens. That's a cheap symbolic check saving expensive geometric search (hybrid agent).

## 7. Settings you can change

- `barista_rules.pl`: add a drink (e.g. `recipe(mocha, [espresso, cocoa, milk]).`), a table, or a new rule
- `scene.py`: `LAYOUTS` (make your own café), `SPOTS`, `SAFETY_MARGIN`, `THETA2_LIMIT`
- `kinematics.py`: `L1`, `L2`
- `planners.py`: `rrt(..., step, goal_bias, max_nodes, shortcut)`
- `motion.py`: `JOINT_SPEED` (how fast the robot moves)

## 8. Troubleshooting

- **`No module named pybullet`**: run `conda activate barista` first.
- **`pip install pybullet` fails to build**: use the conda command above instead of pip.
- **The 3D window opens and freezes**: run from Terminal (not a Jupyter notebook), and close the matplotlib window to continue.
- **Voice hears the wrong words**: speak slowly and close to the mic. Vosk only listens for menu words, extras, numbers and "table".
- **"Prolog not available"**: fine, the Python copy of the rules is used. For real Prolog: `brew install swi-prolog` and `pip install pyswip`.

> Academic honesty: the code was written with help from Claude (AI). Mention that in your
> report the way your course asks, and make sure you can explain every part of it.
