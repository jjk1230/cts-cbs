"""
ABOUT: K Best solution for collaborative task sequencing
"""

from single_kbtsp import SingleKBtsp
import numpy as np
import common as cm
import copy


class MultiRTSPSol:
    """
    A restricted TSP instance.
    A tuple of (setI, setO, solution) and other auxiliary variables.
    """
    def __init__(self, sol, sol_priority_list, cost, cost_dic):
        self.sol = sol
        self.sol_priority_list = sol_priority_list
        self.cost = cost
        self.cost_dic = cost_dic

    def __lt__(self, other):
        return (self.cost, self.sol_priority_list) < (other.cost, other.sol_priority_list)

    def __eq__(self, other):
        if isinstance(other, MultiRTSPSol):
            return (self.cost, self.sol_priority_list) == (other.cost, other.sol_priority_list)
        return False

    def __hash__(self):
        return hash((self.cost, tuple(self.sol_priority_list)))




class CTSKBtsp:
    """
    Section III.B 2) in the paper
    K-best joint task sequencing
    """
    def __init__(self, grids, starts, targets, dests, ac_dict):
        self.grids = grids
        (self.y_range, self.x_range) = self.grids.shape
        self.starts = starts
        self.targets = targets
        self.dests = dests
        self.ac_dict = ac_dict
 
        self.num_robot = len(starts)
        self.target_list_for_agents = [[] for _ in range(self.num_robot)]

        self.cts_kbtsp_open_list = cm.PrioritySet()
        self.kbest_node = list()
        self.last_best_priority_list = [0 for _ in range(self.num_robot)]
        self.multi_singlekbtsp = []
        self.n_tsp_call_cts = 0
        self.n_tsp_time_cts = 0

        self._Init()
        

    def _Init(self):
        """
        Generate the initial solution and Insert into OPEN.
        """
        for target in self.targets:
            for robot_i in self.ac_dict[target]:
                self.target_list_for_agents[robot_i].append(target)
        
        for r_i in range(self.num_robot):
            single_kbtsp_i = SingleKBtsp(self.grids, self.starts[r_i], self.dests[r_i], self.target_list_for_agents[r_i])
            self.multi_singlekbtsp.append(single_kbtsp_i)
        
        cost_dict = dict()
        sol_dic = dict()
        sol_priority_list = []
        total_cost = 0

        for r_i in range(self.num_robot):
            ri_best_node = self.multi_singlekbtsp[r_i].getKthBest(1)
            cost_dict[r_i] = ri_best_node.cost
            sol_dic[r_i] = ri_best_node.sol
            sol_priority_list.append(1)
            total_cost += ri_best_node.cost
        
        multi_rtsp_node = MultiRTSPSol(sol_dic, sol_priority_list, total_cost, cost_dict)

        self.cts_kbtsp_open_list.add(total_cost, multi_rtsp_node)


    def ComputeNextBest(self):
        """
        compute the (self.k_count+1)-th best solution.
        """
        if self.cts_kbtsp_open_list.size() > 0:
            cost, cts_rtsp_node = self.cts_kbtsp_open_list.pop()
            self.kbest_node.append(cts_rtsp_node)
            self.last_best_priority_list = cts_rtsp_node.sol_priority_list

            for rj in range(self.num_robot):
                current_priority_list = copy.deepcopy(self.last_best_priority_list)
                current_priority_list[rj] = current_priority_list[rj] + 1
                if current_priority_list[rj] > self.multi_singlekbtsp[rj].max_num_of_permutation:
                    continue

                cts_rtsp_node_new = copy.deepcopy(cts_rtsp_node)
                rj_best_single_node = self.multi_singlekbtsp[rj].getKthBest(current_priority_list[rj])
                cts_rtsp_node_new.sol[rj] = rj_best_single_node.sol
                cts_rtsp_node_new.sol_priority_list = current_priority_list
                cts_rtsp_node_new.cost_dic[rj] = rj_best_single_node.cost
                cts_rtsp_node_new.cost = sum(cts_rtsp_node_new.cost_dic.values())
                
                self.cts_kbtsp_open_list.add(cts_rtsp_node_new.cost, cts_rtsp_node_new)
            return True
        else:
            return False
    
    def GetNextBestSol(self):
        return self.kbest_node[-1]
    
    def GetTotalTime(self):
        """
        return the total run time of TSP.
        """
        for skbtsp in self.multi_singlekbtsp:
            self.n_tsp_time_cts += skbtsp.n_tsp_time_skb
        return self.n_tsp_time_cts

    def GetTotalCalls(self):
        """
        return the total number of TSP calls.
        """
        for skbtsp in self.multi_singlekbtsp:
            self.n_tsp_call_cts += skbtsp.n_tsp_call_skb
        return self.n_tsp_call_cts



if __name__ == "__main__":
    ny = 10
    nx = 10
    grids = np.zeros((ny,nx))
    grids[5,3:7] = 1 # obstacles

    starts = [11,22,33]
    targets = [72,81,83,40,38,27,66]
    dests = [46,69,19]

    ac_dict = dict()
    ac_dict[72] = {0,1}
    ac_dict[81] = {2,1}
    ac_dict[83] = {0,2}
    ac_dict[40] = {0,1,2}
    ac_dict[38] = {0,1}
    ac_dict[27] = {0,2}
    ac_dict[66] = {1,2}
    
    # print(ac_dict)

    ctskbtsp_solver = CTSKBtsp(grids, starts, targets, dests, ac_dict)
    for i in range(10):
    
        flag = ctskbtsp_solver.ComputeNextBest()
        
        node = ctskbtsp_solver.GetNextBestSol()
        print("---------------------------", i)
        print(node.sol)
        print(node.sol_priority_list)
        print(node.cost)
        print(node.cost_dic)

    

    # node = ctskbtsp_solver.multi_singlekbtsp[1]
    # node = ctskbtsp_solver.multi_singlekbtsp[1].getKthBest(4)
    # print("finalllllllllllllllllllllll")
    # print(node.sol)
    # print(node.id_list)
    # print(node.cost)

    # print(node)