import os
import random

def generate_files(input_folder, output_folder):
    scen_files = [f for f in os.listdir(input_folder) if f.endswith('.scen')]
    
    for scen_file in scen_files:
        scen_path = os.path.join(input_folder, scen_file)
        
        with open(scen_path, 'r') as f:
            lines = f.readlines()
        
        agent_file = scen_file.replace('.scen', '.agent')
        agent_path = os.path.join(output_folder, agent_file)
        with open(agent_path, 'w') as f:
            f.write(lines[0])
            for i in range(1, 21):
                parts = lines[i].split()
                parts[0] = str(i)
                f.write("\t".join(parts) + "\n")

        task_file = scen_file.replace('.scen', '.task')
        task_path = os.path.join(output_folder, task_file)
        with open(task_path, 'w') as f:
            f.write(lines[0])
            for i in range(21, len(lines)):
                parts = lines[i].split()
                parts[0] = str(i - 20)
                
                if random.random() < 0.5:
                    parts[4], parts[5] = parts[4], parts[5]
                else:
                    parts[4], parts[5] = parts[6], parts[7]

                parts[6] = "+".join(map(str, sorted(random.sample(range(5), random.randint(1, 3)))))
                parts[7] = "+".join(map(str, sorted(random.sample(range(10), random.randint(1, 3)))))
                parts[8] = "+".join(map(str, sorted(random.sample(range(20), random.randint(1, 3)))))
                
                f.write("\t".join(parts) + "\n")

if __name__ == "__main__":
    input_folder = "random-32-32-10-initial"
    output_folder = "random-32-32-10"
    
    if not os.path.exists(output_folder):
        os.makedirs(output_folder)
    
    generate_files(input_folder, output_folder)
