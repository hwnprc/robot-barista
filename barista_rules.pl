% barista_rules.pl - the cafe's knowledge base (read ":-" as "if" and "," as "and").
%
% Python turns the spoken order and the counter into facts, e.g.
%     ordered(latte).  at_table(2).  wants(syrup).          <- from the sentence
%     present(kettle).  present(milk_jug).  ...              <- from the scene
% and then asks Prolog:   ?- task(Stations, Table).

:- dynamic ordered/1, at_table/1, wants/1, present/1.

% ---- the menu and the recipes ---------------------------------------------
% recipe(Drink, Ingredients): what goes into the cup, in order.
recipe(latte,         [espresso, milk]).
recipe(americano,     [espresso, hot_water]).
recipe(tea,           [tea_bag, hot_water]).
recipe(hot_chocolate, [cocoa, milk]).

menu(D) :- recipe(D, _).

% Extras the customer can ask for ("with sugar", "with vanilla syrup").
extra(sugar).
extra(syrup).

% source(Ingredient, Station): where the robot gets each ingredient.
source(espresso,  espresso_machine).
source(hot_water, kettle).
source(milk,      milk_jug).
source(tea_bag,   pantry).
source(cocoa,     pantry).
source(sugar,     sugar_jar).
source(syrup,     syrup).

% These stations are built into the bar, so they are always there.
built_in(cup_stack).
built_in(espresso_machine).
built_in(pantry).

% A station is on the counter if it is built in, or Python saw it in the scene.
on_counter(S) :- built_in(S).
on_counter(S) :- present(S).

table(1).  table(2).  table(3).
table_spot(1, table_1).
table_spot(2, table_2).
table_spot(3, table_3).

hot(latte).  hot(americano).  hot(tea).  hot(hot_chocolate).
has_milk(D) :- recipe(D, I), member(milk, I).

% ---- rules ----------------------------------------------------------------
% All ingredients for this order: the recipe, then any extras the customer wants.
ingredients(D, All) :-
    recipe(D, Base),
    findall(E, (wants(E), extra(E)), Extras),
    append(Base, Extras, All).

% We can make the drink if every ingredient's station is on the counter.
can_make(D) :-
    ingredients(D, I),
    forall(member(X, I), (source(X, S), on_counter(S))).

valid_order(D, T) :- ordered(D), menu(D), at_table(T), table(T).

% The robot's job: take a cup from the stack, visit each station in recipe order,
% then serve at the table.
task([cup_stack | Stations], To) :-
    valid_order(D, T),
    can_make(D),
    ingredients(D, I),
    findall(S, (member(X, I), source(X, S)), Stations),
    table_spot(T, To).

% Little "barista knowledge" rules. TODO for you: add your own, e.g.
%   offer_sugar(D) :- ordered(D), D \= hot_chocolate.
needs_lid(D) :- ordered(D), hot(D).
warn_milk(D) :- ordered(D), has_milk(D).

% Why an order fails (so the robot can say something useful).
problem(not_on_menu)    :- ordered(D), \+ menu(D).
problem(no_such_table)  :- at_table(T), \+ table(T).
problem(no_drink_heard) :- \+ ordered(_).
problem(no_table_heard) :- \+ at_table(_).
problem(missing(S))     :- ordered(D), ingredients(D, I), member(X, I),
                           source(X, S), \+ on_counter(S).
