Singlecopter Attitude Control
MATLAB/Simulink Simulation
========================================

Requirements / 실행 환경
- MATLAB R2024a
- Simulink

Execution / 실행 방법
1. Open MATLAB. (MATLAB 실행)
2. Set the current folder to "simulation".
   (현재 작업 폴더를 simulation으로 설정)
3. Run the following command:

   run_singlecopter_simulink_3d

Model Files / 모델 파일
- singlecopter_control_Final.slx
  : Attitude control model

- run_singlecopter_simulink_3d.m
  : 3D flight simulation and visualization

If the script is not recognized / 실행 오류 발생 시:

clear run_singlecopter_simulink_3d
rehash
which run_singlecopter_simulink_3d -all
