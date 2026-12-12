
function run_singlecopter_simulink_3d(sourceModel, useHoverPI)
% Final(4)의 Simulink 신호로 구동하는 3D 비행과 조종 스틱 시연
if nargin < 2, useHoverPI = true; end
if nargin == 0
    sourceModel = fullfile(fileparts(mfilename('fullpath')), ...
        'singlecopter_control_Final.slx');
    if ~isfile(sourceModel)
        sourceModel = fullfile(fileparts(mfilename('fullpath')),'singlecopter_control_Final4.slx');
    end
end
assert(isfile(sourceModel),'Simulink 모델 파일을 찾을 수 없습니다.');
dt = 0.005;
t = (0:dt:21).';
% 이륙 전 평형 상태 계산
settleTime = 35;
simTime = settleTime+t;
altitude = 2.2;
maxVaneDeg = 25;

% 원본 모델을 보존하는 임시 사본
tempDir = tempname;
mkdir(tempDir);
[~,token] = fileparts(tempDir);
model = ['singlecopter_demo_' regexprep(token,'[^a-zA-Z0-9_]','')];
modelFile = fullfile(tempDir,[model '.slx']);
cleanup = onCleanup(@() closeDemoModel(model,tempDir));
copyfile(sourceModel,modelFile);
load_system(modelFile);
set_param(model,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','0.005','StopTime',num2str(simTime(end)),'SignalLogging','on', ...
    'SignalLoggingName','demoLogs','ReturnWorkspaceOutputs','on');

% 중립 호버 후 피치 전진·제동
configureStep([model '/Step'],0,0,dt);
configureStep([model '/Step2'],0,0,dt);
configureStep([model '/Step1'],settleTime+13,0.60,dt);
addCommandSteps(model,2,'Step1',[settleTime+16,-1.08; settleTime+18.3,0.48],dt);
set_param([model '/Constant'],'Value','0.514');
yawIBlock = [model '/Attitude Controller/Yaw Rate Controller/Gain1'];
if useHoverPI
    set_param(yawIBlock,'Gain','0.02');
end
yawKi = get_param(yawIBlock,'Gain');

% 전체 구간에 일정한 잔류 반토크
mass = 1.075;
Izz = 0.005375;
torqueNm = 0.010;
plant = [model '/Yaw Plant'];
set_param([plant '/Angular Acceleration'],'Inputs','|+-+');
add_block('simulink/Sources/Constant',[plant '/Residual torque'], ...
    'Value',num2str(rad2deg(torqueNm/Izz),17));
add_line(plant,'Residual torque/1','Angular Acceleration/3','autorouting','on');

% 방위 유지: 계측 요각이 초기 방향에서 벗어나면 복귀 각속도 생성
ctrl = [model '/Attitude Controller/Yaw Rate Controller'];
add_block('simulink/Discrete/Discrete-Time Integrator',[ctrl '/Heading deg'], ...
    'SampleTime',num2str(dt),'InitialCondition','0');
add_line(ctrl,'yaw_rate_dps/1','Heading deg/1','autorouting','on');
if useHoverPI
    add_block('simulink/Math Operations/Gain',[ctrl '/Heading feedback'], 'Gain','0.8');
    set_param([ctrl '/Sum'],'Inputs','+--');
    add_line(ctrl,'Heading deg/1','Heading feedback/1','autorouting','on');
    add_line(ctrl,'Heading feedback/1','Sum/3','autorouting','on');
end
logPort([ctrl '/Heading deg'],1,'heading_deg');

% 기체 자세와 서보 모델 출력 기록
logPort([model '/Roll Plant'],1,'body_roll');
logPort([model '/Pitch Plant'],1,'body_pitch');
logPort([model '/Step'],1,'stick_roll');
logPort([model '/Demo_Command_Sum_2'],1,'stick_pitch');
logPort([model '/Constant'],1,'stick_throttle');
logPort([model '/Step2'],1,'stick_yaw');
logPort([model '/Yaw Plant'],1,'yaw_rate');
logPort([model '/RC command'],4,'yaw_ref');
logPort([model '/Attitude Controller'],3,'yaw_cmd');
servoNames = {'vane_a','vane_b','vane_c','vane_d'};
for j = 1:4
    logPort([model '/Vane Mixer'],j,['cmd_' servoNames{j}]);
    logPort([model '/Servo Model'],j,servoNames{j});
end
simulation = sim(model);
logs = simulation.get('demoLogs');
roll = sampleSignal(logs,'body_roll',simTime);
pitch = sampleSignal(logs,'body_pitch',simTime);
sticks = [sampleSignal(logs,'stick_yaw',simTime), sampleSignal(logs,'stick_throttle',simTime), ...
          sampleSignal(logs,'stick_roll',simTime), sampleSignal(logs,'stick_pitch',simTime)];
cmd = zeros(numel(t),4);
pos = cmd;
for j = 1:4
    cmd(:,j) = sampleSignal(logs,['cmd_' servoNames{j}],simTime);
    pos(:,j) = sampleSignal(logs,servoNames{j},simTime);
end
yawRate = sampleSignal(logs,'yaw_rate',simTime);
yaw = sampleSignal(logs,'heading_deg',simTime);
fprintf('이륙 이후 최대 방위 오차 %.5f deg, 최대 요 각속도 %.5f deg/s\n', ...
    max(abs(yaw)),max(abs(yawRate)));
yawInfo = [sampleSignal(logs,'yaw_ref',simTime),yawRate,sampleSignal(logs,'yaw_cmd',simTime)];
clear cleanup

% 병진 시각화: 호버 추력 mg, 지면 좌표 추력 방향, 선형 항력
g = 9.80665;
% 이륙 기준 궤적과 고도 유지
liftDuration = 5;
u = min(t/liftDuration,1);
zRef = altitude*(10*u.^3-15*u.^4+6*u.^5);
vRef = altitude/liftDuration*(30*u.^2-60*u.^3+30*u.^4);
aRef = altitude/liftDuration^2*(60*u-180*u.^2+120*u.^3);
maxThrust = mass*g/0.514;
throttle = zeros(size(t));
thrust = 0;
nx = cosd(yaw).*sind(pitch).*cosd(roll) + sind(yaw).*sind(roll);
ny = sind(yaw).*sind(pitch).*cosd(roll) - cosd(yaw).*sind(roll);
nz = cosd(pitch).*cosd(roll);
direction = [nx,ny,nz];
xyz = zeros(numel(t),3);

velocity = zeros(size(xyz));
for k = 2:numel(t)
    j = k-1;
    az = aRef(j) + 3*(zRef(j)-xyz(j,3)) + 3*(vRef(j)-velocity(j,3));
    demand = (mass*(g+az)+0.4*velocity(j,3))/max(0.2,nz(j));
    throttle(j) = max(0,min(1,demand/maxThrust));
    thrust = thrust + (1-exp(-dt/0.08))*(maxThrust*throttle(j)-thrust);
    force = thrust*direction(k-1,:) - [0 0 mass*g] - 0.4*velocity(k-1,:);
    velocity(k,:) = velocity(k-1,:) + dt*force/mass;
    xyz(k,:) = xyz(k-1,:) + dt*(velocity(k-1,:)+velocity(k,:))/2;
    if xyz(k,3) <= 0
        xyz(k,3) = 0;
        velocity(k,3) = max(0,velocity(k,3));
    end
end
throttle(end) = throttle(end-1);
animateFlight(t,xyz,velocity,roll,pitch,yaw,yawInfo,cmd,pos, ...
    maxVaneDeg,sticks,torqueNm,yawKi,zRef,throttle);
end

function configureStep(block,time,amplitude,dt)
set_param(block,'Time',num2str(time),'Before','0','After',num2str(amplitude), ...
    'SampleTime',num2str(dt));
end

function addCommandSteps(model,rcInput,firstName,changes,dt)
% 시연 입력만 더하고 제어 모델의 내부 연결은 유지
rcPorts = get_param([model '/RC command'],'PortHandles');
oldLine = get_param(rcPorts.Inport(rcInput),'Line');
delete_line(oldLine);
sumName = ['Demo_Command_Sum_' num2str(rcInput)];
sumPath = [model '/' sumName];
add_block('simulink/Math Operations/Sum',sumPath, ...
    'Inputs',repmat('+',1,size(changes,1)+1), ...
    'Position',[180 60*rcInput 210 60*rcInput+32]);
add_line(model,[firstName '/1'],[sumName '/1'],'autorouting','on');
for j = 1:size(changes,1)
    name = sprintf('Demo_Step_%d_%d',rcInput,j);
    block = [model '/' name];
    y = 60*rcInput+35*j;
    add_block('simulink/Sources/Step',block,'Position',[50 y 90 y+22]);
    configureStep(block,changes(j,1),changes(j,2),dt);
    add_line(model,[name '/1'],[sumName '/' num2str(j+1)],'autorouting','on');
end
add_line(model,[sumName '/1'],['RC command/' num2str(rcInput)],'autorouting','on');
end

function logPort(block,port,name)
handles = get_param(block,'PortHandles');
set_param(handles.Outport(port),'DataLogging','on', ...
    'DataLoggingNameMode','Custom','DataLoggingName',name);
end

function values = sampleSignal(logs,name,t)
signal = logs.getElement(name).Values;
data = reshape(signal.Data,[],1);
[loggedTime,indices] = unique(signal.Time,'last');
assert(~isempty(loggedTime),'저장된 신호가 없습니다: %s',name);
if isscalar(loggedTime)
    values = repmat(data(indices(1)),size(t));
else
    values = interp1(loggedTime,data(indices),t,'previous','extrap');
end
assert(all(isfinite(values)),'유효하지 않은 로그 값: %s',name);
end

function closeDemoModel(model,tempDir)
if bdIsLoaded(model), close_system(model,0); end
if isfolder(tempDir), rmdir(tempDir,'s'); end
end

function animateFlight(t,xyz,velocity,roll,pitch,yaw,yawInfo,cmd,pos,maxVaneDeg,sticks,torqueNm,yawKi,zRef,throttle)
% 3D 기체와 베인
fig = figure('Name','Singlecopter 3D Flight','NumberTitle','off', ...
    'Color','w','Position',[80,80,1250,720]);
ax = axes(fig,'Position',[0.07 0.14 0.57 0.73]);
hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');
xlim(ax,[-1.55,1.95]);
ylim(ax,[-1.18,1.18]);
zlim(ax,[0,3.30]);
xlabel(ax,'전진 거리 (m)');
ylabel(ax,'좌우 (m)');
zlabel(ax,'고도 (m)');
view(ax,-43,8);
set(ax,'CameraViewAngleMode','manual');
[xGrid,yGrid] = meshgrid(floor(min(xyz(:,1)))-2:ceil(max(xyz(:,1)))+2, ...
    floor(min(xyz(:,2)))-2:ceil(max(xyz(:,2)))+2);
mesh(ax,xGrid,yGrid,zeros(size(xGrid)),'EdgeColor',[.78 .83 .86], ...
    'FaceColor','none','HandleVisibility','off');
trail = plot3(ax,nan,nan,nan,'Color',[.10 .62 .47],'LineWidth',1.5);
body = hgtransform('Parent',ax);
[x,y,z] = cylinder(0.46,42);
surf(x,y,0.78*z-0.36,'Parent',body,'FaceColor',[.24 .45 .62], ...
    'EdgeColor','none');
for height = [-.36 .42]
    patch('XData',x(1,:),'YData',y(1,:),'ZData',height*ones(size(x(1,:))), ...
        'FaceColor',[.31 .56 .68],'EdgeColor','none','Parent',body);
end
% 기수 방향 표시
patch('XData',[.41 .12 .12],'YData',[0 -.10 .10],'ZData',[.425 .425 .425], ...
    'Parent',body,'FaceColor',[1 .82 .16],'EdgeColor',[.3 .23 .08]);
line('XData',[.462 .462],'YData',[0 0],'ZData',[-.34 .40], ...
    'Parent',body,'Color',[1 .82 .16],'LineWidth',4);
rotor = hgtransform('Parent',body);
patch('XData',[-.79 .79 .79 -.79], 'YData',[-.052 -.052 .052 .052], ...
    'ZData',.50*ones(1,4),'FaceColor',[.12 .19 .24], ...
    'EdgeColor','none','Parent',rotor);
vaneColors = [.95 .57 .15; .83 .25 .39; .26 .49 .86; .10 .65 .48];
vaneNames = {'앞 A','오른쪽 B','뒤 C','왼쪽 D'};
% 베인 회전축과 판의 끝선
hinges = gobjects(1,4);
hingeBases = cell(1,4);
vanePatch = gobjects(1,4);
% 화면 각도는 정규화 서보 위치에 ±25° 가정 적용
hingeZ = -.43;
span = [.16,.76];
chord = .42;
for j = 1:4
    heading = -(j-1)*pi/2;
    hingeBases{j} = makehgtform('translate',[0,0,hingeZ]) * ...
        makehgtform('zrotate',heading);
    hinges(j) = hgtransform('Parent',body,'Matrix',hingeBases{j});
    vanePatch(j) = patch('XData',[span fliplr(span)],'YData',zeros(1,4), ...
        'ZData',[0 0 -chord -chord], ...
        'FaceColor',vaneColors(j,:),'EdgeColor',[.15 .20 .25], ...
        'LineWidth',1.2,'Parent',hinges(j),'DisplayName',vaneNames{j});
    line('XData',span,'YData',[0 0],'ZData',[-chord -chord], ...
        'Color',.46*vaneColors(j,:),'LineWidth',3.1,'Parent',hinges(j), ...
        'HandleVisibility','off');
    line('XData',span*cos(heading),'YData',span*sin(heading), ...
        'ZData',hingeZ*[1 1],'Color',[.19 .23 .27],'LineWidth',2.2, ...
        'Parent',body,'HandleVisibility','off');
end
legend(ax,[trail,vanePatch], [{'이동 경로'},vaneNames], ...
    'Location','northwest','AutoUpdate','off');
moveArrow = quiver3(ax,0,0,.05,0,0,0,0,'Color',[.10 .62 .47], ...
    'LineWidth',1.5,'HandleVisibility','off');

% 피치 응답과 조종기 화면
pitchPlot = axes(fig,'Position',[.70 .61 .26 .25]);
plot(pitchPlot,t,yawInfo(:,1),'--',t,yawInfo(:,2),'LineWidth',1.3);
grid(pitchPlot,'on'); xlim(pitchPlot,[0,t(end)]);
title(pitchPlot,'요 스틱 중립 · 요 각속도'); ylabel(pitchPlot,'deg/s');
legend(pitchPlot,{'목표','기체 응답'},'Location','northeast');
pitchCursor = line(pitchPlot,[0,0],ylim(pitchPlot),'Color',[.25 .25 .25],'HandleVisibility','off');
% 조종기 윗면: 왼쪽 요·스로틀, 오른쪽 롤·피치
rcView = axes(fig,'Position',[.685 .09 .30 .25]);
hold(rcView,'on');
axis(rcView,'equal');
xlim(rcView,[-2.5,2.5]);
ylim(rcView,[-1.6,1.6]);
axis(rcView,'off');
rectangle(rcView,'Position',[-2.42,-1.36,4.84,2.72],'Curvature',.18, ...
    'FaceColor',[.10 .17 .23],'EdgeColor',[.16 .27 .35],'LineWidth',1.2);
centers = [-1.19,1.19];
travel = .68;
stickKnob = gobjects(1,2);
stickArm = gobjects(1,2);
title(rcView,'조종기 스틱 · 위에서 본 모습');
horizontal = {'요','롤'};
vertical = {'스로틀','피치'};
for j = 1:2
    xCenter = centers(j);
    rectangle(rcView,'Position',[xCenter-.84,-.84,1.68,1.68],'Curvature',.28, ...
        'FaceColor',[.18 .29 .37],'EdgeColor',[.33 .49 .59]);
    plot(rcView,[xCenter-travel,xCenter+travel],[0,0],':','Color',[.58 .69 .75]);
    plot(rcView,[xCenter,xCenter],[-travel,travel],':','Color',[.58 .69 .75]);
    text(rcView,xCenter,1.06,[vertical{j} ' ↕'],'HorizontalAlignment','center', ...
        'Color',[.87 .93 .96],'FontWeight','bold');
    text(rcView,xCenter,-1.07,[horizontal{j} ' ↔'],'HorizontalAlignment','center', ...
        'Color',[.87 .93 .96],'FontWeight','bold');
    stickArm(j) = plot(rcView,[xCenter,xCenter],[0,0],'-', ...
        'Color',[.43 .79 .72],'LineWidth',2);
    stickKnob(j) = plot(rcView,xCenter,0,'o','MarkerSize',11, ...
        'MarkerFaceColor',[.62 .93 .84],'MarkerEdgeColor',[.09 .34 .29],'LineWidth',1.4);
end
status = sgtitle(fig,'싱글콥터 3D 비행 시연');
panel = axes(fig,'Position',[.68 .365 .31 .19],'Visible','off');
readout = text(panel,0,1,'','VerticalAlignment','top','FontSize',10, ...
    'FontName','Malgun Gothic','Interpreter','none');
annotation(fig,'textbox',[.05 .012 .93 .055],'EdgeColor','none', ...
    'String','스틱 = 조종 입력   |   자동 스로틀 = 고도 제어 출력   |   베인 각도는 ±25° 기준 환산');
% 시간 동기화 애니메이션
clockStart = tic;
for k = 1:4:numel(t)
    if ~isgraphics(fig), return; end
    xlim(ax,xyz(k,1)+[-1.55,1.95]);
    ylim(ax,xyz(k,2)+[-1.18,1.18]);
    body.Matrix = makehgtform('translate',xyz(k,:)+[0 0 .34],'zrotate',deg2rad(yaw(k)), ...
        'yrotate',deg2rad(pitch(k)),'xrotate',deg2rad(roll(k)),'scale',0.4);
    rotor.Matrix = makehgtform('zrotate',10.5*t(k));
    for j = 1:4
        displayAngle = maxVaneDeg*pos(k,j);
        hinges(j).Matrix = hingeBases{j} * makehgtform('xrotate',deg2rad(displayAngle));
    end
    xy = max(-1,min(1,sticks(k,:)));
    xy(2) = 2*max(0,xy(2))-1;
    for j = 1:2
        xKnob = centers(j)+travel*xy(2*j-1);
        yKnob = travel*xy(2*j);
        set(stickKnob(j),'XData',xKnob,'YData',yKnob);
        set(stickArm(j),'XData',[centers(j),xKnob],'YData',[0,yKnob]);
    end
    set(trail,'XData',xyz(1:k,1),'YData',xyz(1:k,2),'ZData',xyz(1:k,3));
    set(moveArrow,'XData',xyz(k,1),'YData',xyz(k,2),'UData',velocity(k,1),'VData',velocity(k,2));
    rows = cell(7,1);
    rows{1} = '서보       명령 (%)      위치 (%)      환산각 (°)';
    for j = 1:4
        rows{j+1} = sprintf('%s       %+6.1f         %+6.1f         %+5.1f', ...
            vaneNames{j},100*cmd(k,j),100*pos(k,j),maxVaneDeg*pos(k,j));
    end
    rows{6} = sprintf('요 목표/응답 %+.1f / %+.1f °/s   ·   요 명령 %+.1f%%', ...
        yawInfo(k,1),yawInfo(k,2),100*yawInfo(k,3));
    rows{7} = sprintf('방위 오차 %+.3f°   ·   상시 외란 %+.3f N·m',yaw(k),torqueNm);
    readout.String = rows;
    pitchCursor.XData = [t(k),t(k)];
    if t(k)<5
        phase = '이륙';
    elseif t(k)<13
        phase = '호버링';
    elseif t(k)<16
        phase = '전진';
    elseif t(k)<18.3
        phase = '제동';
    else
        phase = '스틱 중립';
    end
    status.String = sprintf('%s   |   %4.1f s   |   고도 %.2f / 목표 %.2f m   |   자동 스로틀 %.1f%%',phase,t(k),xyz(k,3),zRef(k),100*throttle(k));
    drawnow limitrate;
    remaining = t(k)-toc(clockStart);
    if remaining>0, pause(remaining); end
end
drawnow;
end
