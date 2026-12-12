# Final project proposal: Robot Barista

*(Draft for the proposal form. Reword it in your own voice before submitting.)*

## Problem Definition

A café robot arm has to make a customer's drink and serve it without knocking anything over on a crowded counter. The customer orders out loud ("a latte with vanilla syrup for table two"), so the robot must understand the order, work out the recipe and which stations to visit (cup, espresso machine, milk, syrup), and then plan collision-free arm moves between them and to the table. Planning is hard because the joints move together, so a small kettle or sugar jar becomes a large, oddly shaped forbidden region in the arm's configuration space (C-space). I will treat each move as a search problem in C-space and compare an optimal grid search with a sampling-based planner.

## Targeted LOs

#aicoding, #search, #ailogic, #robotics, #aiconcepts

## Proposed Solution & Deliverables

I will simulate a two-link SCARA-style arm with a gripper in PyBullet. Offline speech recognition (Vosk) turns the order into logical facts, and a Prolog knowledge base infers the recipe steps, checks that every ingredient is on the counter, and explains why invalid orders are rejected. For each move, inverse kinematics gives the target joint angles, and the arm plans a path with A* on a discretized C-space grid and with RRT, against a straight-line baseline. I will compare the planners on several counter layouts by success rate, path length, planning time, nodes explored and collision checks. I will also discuss when a fast "good enough" plan is more rational than an optimal but expensive one (bounded rationality). Deliverables: Python code, a demo video, plots, and a report.
