"""
ABOUT: K Best TSP solution for single agent
"""

import numpy as np
import common as cm
import single_tsp
import copy
import time
import math

class RestrictedTSP:
    """
    A restricted TSP instance.
    A tuple of (setI, setO, solution) and other auxiliary variables.
    """
    def __init__(self, setI, setO, id_list, sol, cost):
        self.setI = setI  # must include
        self.setO = setO  # must exclude
        self.id_list = id_list
        self.sol = sol  # solution, a dict that encodes a joint sequence
        self.cost = cost  # tour cost.

    def __lt__(self, other):
        return (self.cost, self.id_list) < (other.cost, other.id_list)

    def __eq__(self, other):
        if isinstance(other, RestrictedTSP):
            return (self.cost, self.id_list) == (other.cost, other.id_list)
        return False

    def __hash__(self):
        return hash((self.cost, tuple(self.id_list)))


class SingleKBtsp:
    def __init__(self, grids, start, goal, targets):
        self.grids = grids
        (self.y_range, self.x_range) = self.grids.shape
        self.start = [start]
        self.goal = [goal]
        self.targets = targets
        self.vertexs = self.start + self.targets + self.goal
        self.num_of_vertexs = len(self.vertexs)

        self.cost_matrix = self.calcCostMat()

        self.single_kbtsp_open_list = cm.PrioritySet()
        self.kbest_nodes = list()
        self.n_tsp_call_skb = 0
        self.n_tsp_time_skb = 0

        self.max_num_of_permutation = math.factorial(self.num_of_vertexs-2)

        self._Init()
    
    def calcCostMat(self):
        cost_matrix = np.zeros((self.num_of_vertexs, self.num_of_vertexs), dtype=int)
        for i in range(self.num_of_vertexs):
            for j in range(i+1, self.num_of_vertexs):
                cost_matrix[i,j] = len( cm.gridAstar(self.grids, self.vertexs[i], self.vertexs[j]) ) - 1
                if i != 0:
                    cost_matrix[j,i] = cost_matrix[i,j]
        return cost_matrix

    def _Init(self):
        timing_point1 = time.perf_counter()
        cost, id_list = single_tsp.singleTSPSolver(self.num_of_vertexs, self.cost_matrix, set(), set())
        duration = time.perf_counter() - timing_point1
        self.n_tsp_call_skb += 1
        self.n_tsp_time_skb += self.n_tsp_time_skb + duration
        path_node_list = self.idList2Path(id_list)

        rtsp_node = RestrictedTSP(set(), set(), id_list, path_node_list, cost)

        self.single_kbtsp_open_list.add(cost, rtsp_node)

    def getKthBest(self, k):
        if len(self.kbest_nodes) >= k:
          return self.kbest_nodes[k-1]
        else:
            while self.single_kbtsp_open_list.size() > 0:
                (cost, rtsp_node) = self.single_kbtsp_open_list.pop()
                self.kbest_nodes.append(rtsp_node)

                edge_set = self.idList2EdgeSet(rtsp_node.id_list)
                edge_list = list(edge_set)
                for i in range(len(edge_list)):
                    rtsp_node_new = copy.deepcopy(rtsp_node)
                    rtsp_node_new.setI |= set(edge_list[:i])
                    rtsp_node_new.setO |= {edge_list[i]}

                    timing_point1 = time.perf_counter()
                    cost, id_list = single_tsp.singleTSPSolver(self.num_of_vertexs, self.cost_matrix, rtsp_node_new.setI, rtsp_node_new.setO)
                    duration = time.perf_counter() - timing_point1
                    self.n_tsp_time_skb += duration
                    
                    self.n_tsp_call_skb += 1
                    if cost == None:
                        continue
                    else:
                        path_node_list = self.idList2Path(id_list)

                        rtsp_node_new.id_list = id_list
                        rtsp_node_new.sol = path_node_list
                        rtsp_node_new.cost = cost

                        self.single_kbtsp_open_list.add(cost, rtsp_node_new)
                
                if len(self.kbest_nodes) == k:
                    return self.kbest_nodes[k-1]
            return None
            

    def idList2Path(self, id_list):
        path_node_list = []
        for index in id_list:
            path_node_list.append(self.vertexs[index])
        
        return path_node_list
    
    def idList2EdgeSet(self, id_list):
        """
        Convert a list of nodes to a set of edges.
        Parameters:
        node_list (list): A list of nodes.
        Returns:
        set: A set of edges represented as tuples.
        """
        edge_set = set()
        for i in range(len(id_list) - 1):
            edge_set.add((id_list[i], id_list[i + 1]))
        return edge_set


if __name__ == "__main__":
    ny = 10
    nx = 10
    grids = np.zeros((ny,nx))
    grids[5,3:7] = 1 # obstacles

    start = 11
    goal = 46
    targets = [72,81,83,40]

    siglekbtsp_example = SingleKBtsp(grids, start, goal, targets)
    node = siglekbtsp_example.getKthBest(1)
    node = siglekbtsp_example.getKthBest(2)
    print(node)
    print(node.sol)
    print(node.id_list)
    print(node.cost)

