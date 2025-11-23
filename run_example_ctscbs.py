"""
ABOUT: Entrypoint to the code.
"""
import os, sys
sys.path.append(os.path.abspath('./libctsmapf'))
import numpy as np
import ctscbs
import cts_kbtsp

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button


def run_CTSCBS(grids, starts, targets, dests, ac_dict, configs, order_cons_flag):
    """
    With assignment constraints.
    """
    print("------run_CTSCBS------")

    ctskbtsp_solver = cts_kbtsp.CTSKBtsp(grids, starts, targets, dests, ac_dict)
    
    ctscbs_planner = ctscbs.CtscbsFramework(ctskbtsp_solver, grids, starts, targets, dests, configs, ac_dict, order_cons_flag)
    path_set, search_res = ctscbs_planner.Search()
    res_dict = dict()
    res_dict["path_set"] = path_set
    res_dict["round"] = search_res[0] # = num of high level nodes closed.
    res_dict["best_g_value"] = search_res[1]
    res_dict["open_list_size"] = search_res[3]
    res_dict["num_low_level_expanded"] = search_res[4]
    res_dict["low_level_time"] = search_res[5]
    res_dict["search_success"] = search_res[6]
    res_dict["search_time"] = search_res[7]
    res_dict["n_tsp_call"] = search_res[8]
    res_dict["n_tsp_time"] = search_res[9]
    res_dict["n_roots"] = search_res[10]
    print(res_dict)

    return res_dict

def animate_paths(result_dict, starts, targets, dests, grids, ac_dict, plot_lines=True):
    (yd, xd) = grids.shape
    path_set = result_dict['path_set']
    num_robots = len(path_set)
    colors = plt.cm.viridis(np.linspace(0, 1, num_robots))

    fig, ax = plt.subplots(figsize=(7, 5))
    ax.set_xlim(-0.5, xd - 0.5)
    ax.set_ylim(-0.5, yd - 0.5) 
    ax.tick_params(axis='x', labelsize=14)
    ax.tick_params(axis='y', labelsize=14)
    ax.set_title('Robot Paths Animation', fontsize=14)

    fig.patch.set_facecolor('lightgrey')
    ax.set_facecolor('lightgrey')

    for spine in ax.spines.values():
        spine.set_linewidth(2)

    ax.set_xticks(np.arange(-0.5, xd, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, yd, 1), minor=True)
    ax.grid(which='minor', color='gray', linestyle='--', linewidth=0.5)

    ax.set_aspect('equal', adjustable='box')

    lines = []
    points = []
    start_markers = []
    dest_markers = []
    task_labels = {}
    for i in range(num_robots):
        if plot_lines:
            line, = ax.plot([], [], lw=2, color=colors[i])
            lines.append(line)
        point, = ax.plot([], [], 's', color=colors[i], markersize=20, label=f'Robot {i}')
        start_marker, = ax.plot([], [], 'o', color=colors[i], markersize=0)
        dest_marker, = ax.plot([], [], '*', color=colors[i], markersize=25, zorder=5)
        points.append(point)
        start_markers.append(start_marker)
        dest_markers.append(dest_marker)

    target_markers = []
    text_annotations = []
    for target in targets:
        marker = ax.plot(target % xd, target // xd, '^', color='red', markersize=15)
        target_markers.append(marker)
        robots = ','.join(map(str, ac_dict[target]))
        text = ax.text(target % xd, target // xd + 0.3, robots, color='black', fontsize=12, ha='center', va='center')
        text_annotations.append(text)
        task_labels[target] = [] 

    for i in range(len(grids)):
        for j in range(len(grids[i])):
            if grids[i, j] == 1:
                ax.add_patch(plt.Rectangle((j - 0.3, i - 0.3), 0.6, 0.6, color='black'))

    task_text_annotations = {}

    def update(frame):
        for i, (point, start_marker, dest_marker) in enumerate(zip(points, start_markers, dest_markers)):
            lx, ly, lt = path_set[i]
            if frame >= len(lx):
                index = next((idx for idx, t in enumerate(lt) if t == float('inf')), len(lx) - 1)
            else:
                index = frame
            if plot_lines:
                lines[i].set_data(lx[:index + 1], ly[:index + 1])
            point.set_data(lx[index], ly[index])
            if frame == 0:
                start_x, start_y = starts[i] % xd, starts[i] // xd
                dest_x, dest_y = dests[i] % xd, dests[i] // xd
                start_marker.set_data(start_x, start_y)
                dest_marker.set_data(dest_x, dest_y)

            if ly[index] * xd + lx[index] in targets and i in ac_dict[ly[index] * xd + lx[index]]:
                task_pos = ly[index] * xd + lx[index]
                if i not in task_labels[task_pos]: 
                    task_labels[task_pos].append(i) 

                    if task_pos in task_text_annotations:
                        task_text_annotations[task_pos].remove()

                    text_annotation = ax.text(task_pos % xd, task_pos // xd - 0.3, ','.join(map(str, task_labels[task_pos])), color='red', fontsize=12, ha='center', va='center', zorder=10)
                    task_text_annotations[task_pos] = text_annotation

        for annotation in text_annotations:
            annotation.set_visible(True)

        return lines + points + start_markers + dest_markers + [marker for sublist in target_markers for marker in sublist] + list(task_text_annotations.values())

    anim = FuncAnimation(fig, update, frames=np.max([len(lx) for lx, ly, lt in path_set.values()]), init_func=lambda: [], blit=True, interval=1000, repeat=False)

    axplay = plt.axes([0.7, 0.05, 0.1, 0.075])
    axpause = plt.axes([0.81, 0.05, 0.1, 0.075])
    bplay = Button(axplay, 'Play')
    bpause = Button(axpause, 'Pause')

    def play(event):
        anim.event_source.start()

    def pause(event):
        anim.event_source.stop()

    bplay.on_clicked(play)
    bpause.on_clicked(pause)

    ax.legend()
    plt.show()

def save_animation_process(result_dict, starts, targets, dests, grids, ac_dict, plot_lines=True):
    (yd, xd) = grids.shape
    path_set = result_dict['path_set']
    num_robots = len(path_set)
    colors = plt.cm.viridis(np.linspace(0, 1, num_robots))

    fig, ax = plt.subplots(figsize=(7, 5))
    ax.set_xlim(-0.5, xd - 0.5)
    ax.set_ylim(-0.5, yd - 0.5)
    ax.tick_params(axis='x', labelsize=14)
    ax.tick_params(axis='y', labelsize=14)
    ax.set_title('Robot Paths Animation', fontsize=14)
    fig.patch.set_facecolor('lightgrey')
    ax.set_facecolor('lightgrey')

    for spine in ax.spines.values():
        spine.set_linewidth(2)

    ax.set_xticks(np.arange(-0.5, xd, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, yd, 1), minor=True)
    ax.grid(which='minor', color='gray', linestyle='--', linewidth=0.5)
    ax.set_aspect('equal', adjustable='box')

    lines = []
    points = []
    start_markers = []
    dest_markers = []
    task_labels = {}

    for i in range(num_robots):
        if plot_lines:
            line, = ax.plot([], [], lw=2, color=colors[i])
            lines.append(line)
        point, = ax.plot([], [], 's', color=colors[i], markersize=20, label=f'Robot {i}')
        start_marker, = ax.plot([], [], 'o', color=colors[i], markersize=0)
        dest_marker, = ax.plot([], [], '*', color=colors[i], markersize=25, zorder=5)
        points.append(point)
        start_markers.append(start_marker)
        dest_markers.append(dest_marker)

    target_markers = []
    text_annotations = []
    for target in targets:
        marker = ax.plot(target % xd, target // xd, '^', color='red', markersize=15)
        target_markers.append(marker)
        robots = ','.join(map(str, ac_dict[target]))
        text = ax.text(target % xd, target // xd + 0.3, robots, color='black', fontsize=12, ha='center', va='center')
        text_annotations.append(text)
        task_labels[target] = []

    for i in range(len(grids)):
        for j in range(len(grids[i])):
            if grids[i, j] == 1:
                ax.add_patch(plt.Rectangle((j - 0.3, i - 0.3), 0.6, 0.6, color='black'))

    output_dir = 'real-robot-test'
    os.makedirs(output_dir, exist_ok=True)

    task_text_annotations = {}

    def update(frame):
        for i, (point, start_marker, dest_marker) in enumerate(zip(points, start_markers, dest_markers)):
            lx, ly, lt = path_set[i]
            index = min(frame, len(lx) - 1)

            if plot_lines:
                lines[i].set_data(lx[:index + 1], ly[:index + 1])
            point.set_data(lx[index], ly[index])
            if frame == 0:
                start_x, start_y = starts[i] % xd, starts[i] // xd
                dest_x, dest_y = dests[i] % xd, dests[i] // xd
                start_marker.set_data(start_x, start_y)
                dest_marker.set_data(dest_x, dest_y)

            if ly[index] * xd + lx[index] in targets and i in ac_dict[ly[index] * xd + lx[index]]:
                task_pos = ly[index] * xd + lx[index]
                if i not in task_labels[task_pos]:
                    task_labels[task_pos].append(i)
                    if task_pos in task_text_annotations:
                        task_text_annotations[task_pos].remove()
                    text_annotation = ax.text(task_pos % xd, task_pos // xd - 0.3, ','.join(map(str, task_labels[task_pos])), color='red', fontsize=12, ha='center', va='center', zorder=10)
                    task_text_annotations[task_pos] = text_annotation

        plt.savefig(os.path.join(output_dir, f'frame_{frame:03d}.png'))

        return lines + points + start_markers + dest_markers + [marker for sublist in target_markers for marker in sublist] + list(task_text_annotations.values())

    anim = FuncAnimation(fig, update, frames=np.max([len(lx) for lx, ly, lt in path_set.values()]), init_func=lambda: [], blit=True, interval=1000, repeat=False)

    plt.show()

if __name__ == '__main__':
    print("begin of main")
    ny = 10
    nx = 10
    grids = np.zeros((ny,nx))
    grids[5,3:7] = 1 # obstacles

    starts = [11,22,33]
    targets = [72,81,83,40,38]
    dests = [46,69,19]
    ac_dict = dict()
    ac_dict[72] = [0,1]
    ac_dict[81] = [1,2]
    ac_dict[83] = [0,1,2]
    ac_dict[40] = [2,0]
    ac_dict[38] = [1,0]

    print("Assignment constraints : ", ac_dict)

    configs = dict()
    configs["time_limit"] = 60
    configs["eps"] = 0.0

    order_cons_flag = False
    plot_lines = False

    result_dict = run_CTSCBS(grids, starts, targets, dests, ac_dict, configs, order_cons_flag)

    animate_paths(result_dict, starts, targets, dests, grids, ac_dict, plot_lines)

    print("end of main")