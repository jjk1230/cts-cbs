"""
ABOUT: Utilities for common functions
borrowed from https://github.com/rap-lab-org/public_pymcpf
"""
import numpy as np
import heapq as hpq

class PrioritySet:
    """
    Priority queue, min-heap.
    """
    def __init__(self):
        self.heap_ = []
        self.set_ = set()
    
    def add(self, pri, d):
        if d not in self.set_:
            hpq.heappush(self.heap_, (pri, d))
            self.set_.add(d)
    
    def pop(self):
        while self.heap_:
            pri, d = hpq.heappop(self.heap_)
            if d in self.set_:
                self.set_.remove(d)
                return pri, d
        raise KeyError("pop from an empty priority set")
    
    def size(self):
        return len(self.set_)
    
    def print(self):
        print(self.heap_)
        print(self.set_)
    
    def remove(self, d):
        if d not in self.set_:
            return False
        self.set_.remove(d)
        return True


def gridAstar(grids, start, goal, w=1.0):
  """
  Four-connected Grid
  Return a path (in REVERSE order!)
  a path is a list of node ID (not x,y!)
  """
  output = list()
  (nyt, nxt) = grids.shape
  action_set_x = [-1,0,1,0]
  action_set_y = [0,-1,0,1]
  open_list = []
  hpq.heappush(open_list, (0, start))
  close_set = dict()
  parent_dict = dict()
  parent_dict[start] = -1
  g_dict = dict()
  g_dict[start] = 0
  gx = goal % nxt
  gy = int(np.floor(goal/nxt))
  search_success = True
  while True:
    if len(open_list) == 0:
      search_success = False
      break
    cnode = hpq.heappop(open_list)
    cid = cnode[1]
    curr_cost = g_dict[cid]
    if cid in close_set:
      continue
    close_set[cid] = 1
    if cid == goal:
      break
    cx = cid % nxt
    cy = int(np.floor(cid / nxt))
    for action_idx in range(len(action_set_x)):
      nx = cx + action_set_x[action_idx]
      ny = cy + action_set_y[action_idx]
      if ny < 0 or ny >= nyt or nx < 0 or nx >= nxt:
        continue
      if grids[ny,nx] > 0.5:
        continue
      nid = ny*nxt+nx
      heu = np.abs(gx-nx) + np.abs(gy-ny)
      gnew = curr_cost+1
      if (nid) not in close_set:
        if (nid) not in g_dict:
          hpq.heappush(open_list, (gnew+w*heu, nid))
          g_dict[nid] = gnew
          parent_dict[nid] = cid
        else: 
          if (gnew < g_dict[nid]):
            hpq.heappush(open_list, (gnew+w*heu, nid))
            g_dict[nid] = gnew
            parent_dict[nid] = cid

  if search_success:
    cid = goal
    output.append(cid)
    while parent_dict[cid] != -1 :
      cid = parent_dict[cid]
      output.append(cid)
  else:
    print(" fail to plan !")
  return output

def ItvOverlap(ita,itb,jta,jtb):
  """
  check if two time interval are overlapped or not.
  """
  if ita >= jtb or jta >= itb:
    return False, -1.0, -1.0

  tlb = jta
  if ita >= jta:
    tlb = ita
  tub = jtb
  if itb <= jtb:
    tub = itb
  return True, tlb, tub
