# Collaborative Task Sequencing - Conflict-Based Search

This proejct addresses a generalization problem of Multi-Agent Pathfinding (MAPF), called Collaborative Task Sequencing - Multi-Agent Pathfinding (CTS-MAPF), where agents must plan collision-free paths and visit a series of intermediate task locations in an optimized order before reaching their final destinations. To address this problem, we propose a new approach, Collaborative Task Sequencing - Conflict-Based Search (CTS-CBS), which conducts a two-level search. In the high level, it generates a search forest, where each tree corresponds to a joint task sequence derived from the jTSP solution. In the low level, CTS-CBS performs constrained single-agent path planning to generate paths for each agent while adhering to high-level constraints. 

<p align="center">
<img src="img/animation_without_order.gif" alt="" hspace="15" style=" border: #FFFFFF 2px none;">
</p>

(Fig 1: A conflict-free joint path to a CTS-MAPF problem instance. The purple, yellow, and green squares represent the robots, with corresponding colored stars indicating their respective destinations. The red triangles denote tasks, and the numbers above indicate which robots are assigned to each task. During the experiment, the red numbers below each task triangle represent the robots that have already reached that task.)

## Requirements

* We use Python (3.8.19) and Ubuntu 20.04.
* We employ Gurobi as the solver for our TSP subproblems. To reproduce our results, you need to install the Gurobi optimizer on your machine (an academic license may be required). The official download page is available at (https://www.gurobi.com/). In our experiments, we use Gurobi version 11.0.2.

## Instructions:

* Run `python3 run_example_ctscbs.py` to run the example, which shows how to use the code.
