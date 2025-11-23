"""
ABOUT: TSP modeling and solving for single agent
"""

import gurobipy as gp
from gurobipy import GRB
import numpy as np

def singleTSPSolver(n, dist_matrix, Ie, Oe):
    m = gp.Model()
    m.setParam('OutputFlag', 0)

    start_id = 0
    end_id = n-1

    vars = {}
    for i in range(n):
        for j in range(n):
            if i != j:
                vars[i, j] = m.addVar(obj=dist_matrix[i][j], vtype=GRB.BINARY, name=f'x_{i}_{j}')

    for i in range(n):
        m.addConstr(sum(vars[i, j] for j in range(n) if j != i) == 1, name=f'out_{i}')
        m.addConstr(sum(vars[j, i] for j in range(n) if j != i) == 1, name=f'in_{i}')

    m.addConstr(vars[end_id, start_id] == 1, name=f'fixed_{end_id}_{start_id}')

    u = m.addVars(n, vtype=GRB.INTEGER, name='u')
    for i in range(1, n):
        for j in range(1, n):
            if i != j:
                m.addConstr(u[i] - u[j] + n * vars[i, j] <= n - 1, name=f'subtour_{i}_{j}')

    for (i, j) in Ie:
        if (i, j) in vars:
            m.addConstr(vars[i, j] == 1, name=f'include_{i}_{j}')

    for (i, j) in Oe:
        if (i, j) in vars:
            m.addConstr(vars[i, j] == 0, name=f'exclude_{i}_{j}')

    m.setObjective(gp.quicksum(vars[i, j] * dist_matrix[i][j] for i in range(n) for j in range(n) if i != j), GRB.MINIMIZE)
    m.Params.MIPGap = 0.0

    m.optimize()

    if m.status == GRB.OPTIMAL:
        solution = m.getAttr('x', vars)
        selected_edges = [(i, j) for i in range(n) for j in range(n) if i != j and solution[i, j] > 0.5]
        
        path = [start_id]
        current_node = start_id
        total_cost = 0
        while len(path) != n:
            for i, j in selected_edges:
                if i == current_node:
                    path.append(j)
                    total_cost += dist_matrix[i][j]
                    current_node = j
                    break
        
        return total_cost, path
    else:
        # print("No optimal solution found")
        return None, None

# n = 5
# dist_matrix = np.array([
#     [0, 22.0, 39.0, 12.0,  7],
#     [0,  0, 21, 12, 29],
#     [0, 21,  0, 27, 46],
#     [0, 12, 27,  0, 19],
#     [ 0, 29, 46, 19,  0]
# ])
# Ie = {(0,1)} 
# Oe = {(1,2)} 

# total_cost, path = singleTSPSolver(n, dist_matrix, Ie, Oe)
# print("Optimal path:", path)
# print("Total cost:", total_cost)


