import sys
sys.path.insert(0, '/home/rarebot/ros2_ws/src/cuboid_annotator/cuboid_annotator')
from STEP_10 import load_offline_model, offline_j2_phys
load_offline_model()

print('j2_enc 扫描（j1=0, j3=0）：')
for j2_enc in [20, 25, 30, 35, 40, 45]:
    j2_phys = offline_j2_phys(0, j2_enc, 0)
    print(f'j2_enc={j2_enc}° → j2_phys={j2_phys:+.2f}°  delta={j2_phys-j2_enc:+.2f}°')
