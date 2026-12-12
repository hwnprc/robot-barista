"""
order_logic.py - from "a latte with vanilla syrup for table two" to a robot plan.

Two steps:
  1. parse_order(text): find the drink, the extras and the table number in the
     sentence and turn them into facts:  ordered(latte), wants(syrup), at_table(2)
  2. decide(facts, present): ask the rules in barista_rules.pl what to do.
     `present` lists the stations Python can see on the counter (kettle, milk_jug, ...).
     The answer:
       task(Stations, To) -> visit cup_stack, then each station in recipe order, then serve at To
       needs_lid(D), warn_milk(D)  -> extra things to say
       problem(P)                  -> why the order can't be made

If SWI-Prolog + pyswip are installed we really run Prolog. If not, a small Python
copy of the same rules is used, so the project still runs everywhere.
"""
import os
import re

# Words we listen for. Drinks NOT on the menu are listed too, so the robot can say
# "sorry, no cappuccino" instead of ignoring the word.
DRINK_WORDS = {
    "latte": "latte", "lattes": "latte",
    "americano": "americano", "coffee": "americano",
    "tea": "tea", "chai": "tea",
    "hot chocolate": "hot_chocolate", "chocolate": "hot_chocolate", "cocoa": "hot_chocolate",
    "cappuccino": "cappuccino", "mocha": "mocha", "espresso": "espresso", "smoothie": "smoothie",
}
EXTRA_WORDS = {"sugar": "sugar", "sweet": "sugar", "syrup": "syrup", "vanilla": "syrup",
               "caramel": "syrup", "hazelnut": "syrup"}
NUMBER_WORDS = {"one": 1, "two": 2, "to": 2, "too": 2, "three": 3, "four": 4, "five": 5,
                "1": 1, "2": 2, "3": 3, "4": 4, "5": 5, "won": 1, "tree": 3, "for": 4}

RULES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "barista_rules.pl")

# The words the speech recogniser is allowed to hear (makes offline recognition much more accurate)
VOCABULARY = sorted({w for k in DRINK_WORDS for w in k.split()} | set(EXTRA_WORDS) |
                    {"one", "two", "three", "four", "five", "table", "bring", "a", "the", "to",
                     "please", "can", "i", "get", "have", "an", "for", "and", "number", "with",
                     "make", "me", "some"})


def parse_order(text):
    """Return a list of facts like [("ordered", "latte"), ("wants", "syrup"), ("at_table", 2)]."""
    text = text.lower().strip()
    facts = []
    # longest drink names first, so "hot chocolate" wins over "chocolate"
    for word in sorted(DRINK_WORDS, key=len, reverse=True):
        if re.search(r"\b" + word + r"\b", text):
            facts.append(("ordered", DRINK_WORDS[word]))
            text = text.replace(word, " ")      # so "chocolate" isn't read again
            break
    for word, extra in EXTRA_WORDS.items():
        if re.search(r"\b" + word + r"\b", text) and ("wants", extra) not in facts:
            facts.append(("wants", extra))
    m = re.search(r"table\s+(?:number\s+)?(\w+)", text)
    if m and m.group(1) in NUMBER_WORDS:
        facts.append(("at_table", NUMBER_WORDS[m.group(1)]))
    return facts


# --------------------------------------------------------------------------- #
# Option A: real Prolog through pyswip
# --------------------------------------------------------------------------- #
def _decide_prolog(facts, present):
    from pyswip import Prolog
    prolog = Prolog()
    if not getattr(prolog, "_barista_loaded", False):
        prolog.consult(RULES_FILE)
        Prolog._barista_loaded = True
    for pred in ("ordered(_)", "at_table(_)", "wants(_)", "present(_)"):
        prolog.retractall(pred)
    for name, value in facts:
        prolog.assertz(f"{name}({value})")
    for station in present:
        prolog.assertz(f"present({station})")
    tasks = list(prolog.query("task(Stations, To)", maxresult=1))
    result = {
        "task": ([str(s) for s in tasks[0]["Stations"]], str(tasks[0]["To"])) if tasks else None,
        "notes": [f"needs a lid ({r['D']})" for r in prolog.query("needs_lid(D)")] +
                 [f"contains milk ({r['D']})" for r in prolog.query("warn_milk(D)")],
        "problems": sorted({str(r["P"]) for r in prolog.query("problem(P)")}),
        "engine": "Prolog (pyswip)",
    }
    return result


# --------------------------------------------------------------------------- #
# Option B: the same rules written in Python (used when Prolog isn't installed)
# --------------------------------------------------------------------------- #
RECIPE = {"latte": ["espresso", "milk"], "americano": ["espresso", "hot_water"],
          "tea": ["tea_bag", "hot_water"], "hot_chocolate": ["cocoa", "milk"]}
EXTRAS = ["sugar", "syrup"]
SOURCE = {"espresso": "espresso_machine", "hot_water": "kettle", "milk": "milk_jug",
          "tea_bag": "pantry", "cocoa": "pantry", "sugar": "sugar_jar", "syrup": "syrup"}
BUILT_IN = {"cup_stack", "espresso_machine", "pantry"}
TABLE_SPOT = {1: "table_1", 2: "table_2", 3: "table_3"}
HOT = {"latte", "americano", "tea", "hot_chocolate"}


def _decide_python(facts, present):
    drinks = [v for k, v in facts if k == "ordered"]
    tables = [v for k, v in facts if k == "at_table"]
    wants = [v for k, v in facts if k == "wants"]
    on_counter = BUILT_IN | set(present)                 # on_counter(S) :- built_in(S) ; present(S).
    task, problems = None, set()
    for d in drinks:
        if d not in RECIPE:
            problems.add("not_on_menu")
            continue
        ingredients = RECIPE[d] + [e for e in wants if e in EXTRAS]        # ingredients(D, All)
        missing = [SOURCE[x] for x in ingredients if SOURCE[x] not in on_counter]
        problems |= {f"missing({s})" for s in missing}
        for t in tables:
            if t in TABLE_SPOT and not missing:          # task(...) :- valid_order, can_make, ...
                task = (["cup_stack"] + [SOURCE[x] for x in ingredients], TABLE_SPOT[t])
    if any(t not in TABLE_SPOT for t in tables):
        problems.add("no_such_table")
    if not drinks:
        problems.add("no_drink_heard")
    if not tables:
        problems.add("no_table_heard")
    notes = [f"needs a lid ({d})" for d in drinks if d in HOT] + \
            [f"contains milk ({d})" for d in drinks if "milk" in RECIPE.get(d, [])]
    return {"task": task, "notes": notes, "problems": sorted(problems), "engine": "Python copy of the rules"}


_warned = []


def decide(facts, present=("kettle", "milk_jug", "sugar_jar", "syrup"), use_prolog=True):
    if use_prolog:
        try:
            return _decide_prolog(facts, present)
        except Exception as e:  # pyswip or SWI-Prolog missing
            if not _warned:
                print(f"  (Prolog not available: {type(e).__name__}. Using the Python copy of the rules.)")
                _warned.append(1)
    return _decide_python(facts, present)


if __name__ == "__main__":
    # Try it:  python order_logic.py
    for sentence, present in [
            ("Bring a latte with vanilla syrup to table two please", ["kettle", "milk_jug", "sugar_jar", "syrup"]),
            ("can I get a tea with sugar for table 3", ["kettle", "milk_jug", "sugar_jar", "syrup"]),
            ("hot chocolate for table one", ["kettle", "sugar_jar"]),
            ("one cappuccino to table one", ["kettle", "milk_jug"]),
            ("americano table five", ["kettle"]),
            ("coffee please", ["kettle"])]:
        facts = parse_order(sentence)
        print(f"{sentence!r}  (on the counter: {present})\n   facts: {facts}")
        for engine in (True, False):
            print(f"   {decide(facts, present, use_prolog=engine)}")
        print()
