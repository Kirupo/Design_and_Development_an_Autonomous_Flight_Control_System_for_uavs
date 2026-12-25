function make_models(whichModels)
if nargin==0,whichModels=1:3;end
load_system('simulink');
for j=whichModels
 names={'single_pid','cascade_pid','comparison'};
 m=names{j};
 new_system(m);
 set_param(m,'SolverType','Fixed-step','Solver','ode4','FixedStep','0.001','StopTime','Tsim','ReturnWorkspaceOutputs','on','ReturnWorkspaceOutputsName','out');
 sources(m,j==3);
 if j<3
  flight(m,j==2,false);
 else
  for i=1:2
   n={'Single PID','Cascade PID'}; b=n{i}; y=110+245*(i-1);
   add(m,'SubSystem',b,[320 y 500 y+175]);
   flight([m '/' b],i==2,true);
   wire(m,'Reference/1',[b '/1']);wire(m,'Wind switch/1',[b '/2']);
  end
  displays(m,{'Single PID','Cascade PID'},650,100);
 end
 testPanels(m,j);
 set_param(m,'ZoomFactor','65');
 % Load the adjacent script on first use, and recover after a workspace clear.
 setup = sprintf(['if ~all(ismember({''ref'',''dist'',''t_dist'',''Tsim'',''att_mode'',''Kp'',''Ki'',''Kd'',''Kpr'',''Kir'',''Kdr'',''Ko'',''rmax'',''umax'',''m'',''g'',''Ix'',''Iy'',''Iz'',''Iscale'',''Bmix'',''Binv'',''Tmax'',''gyro_noise'',''tau_f'',''tm''},who)), ' ...
     'run(fullfile(fileparts(get_param(''%s'',''FileName'')),''parameters.m'')); end'],m);
 set_param(m,'PostLoadFcn',setup,'InitFcn',setup);
 save_system(m);
 print(['-s' m],'-dpng','-r100',['diagrams/' m '.png']);
 close_system(m,0);
 fprintf('Saved %s\n',m);
end
end

function sources(s,compare)
x=755;y=282;
if compare,x=40;y=330;end
ax={'Z','Roll','Pitch','Yaw','X','Y'};
add(s,'Mux','Reference',[-35 55 -30 475],'Inputs','6','ShowName','off');
for i=1:6
 h=90+(i-1)*70; name=[ax{i} ' reference'];
 add(s,'Step',name,[-165 h-15 -135 h+15],'Time','0','Before','0','After',sprintf('ref(%d)',i),'SampleTime','0');
 wire(s,[name '/1'],sprintf('Reference/%d',i));
end
add(s,'SubSystem','Disturbance',[x-25 y-5 x+60 y+45]);
u=[s '/Disturbance'];
add(u,'Mux','Loads',[235 35 240 455],'Inputs','6','ShowName','off');
for i=1:6
 h=70+(i-1)*70;name=[ax{i} ' load'];
 add(u,'Step',name,[45 h-15 75 h+15],'Time','t_dist','Before','0','After',sprintf('dist(%d)',i),'SampleTime','0');
 wire(u,[name '/1'],sprintf('Loads/%d',i));
end
add(u,'Outport','Forces',[310 238 340 252]);wire(u,'Loads/1','Forces/1');
add(s,'Constant','No load',[x y+80 x+65 y+105],'Value','zeros(1,6)');
add_block('simulink/Signal Routing/Manual Switch',[s '/Wind switch'],'Position',[x+100 y+17 x+140 y+77],'sw','1');
wire(s,'Disturbance/1','Wind switch/1');wire(s,'No load/1','Wind switch/2');
end

function testPanels(m,j)
ax={'Z','Roll','Pitch','Yaw','X','Y'};
titles={'Z (m)','Roll (deg)','Pitch (deg)','Yaw (deg)','X (m)','Y (m)'};
modes={'Step response','Disturbance rejection'};
kinds={'Step inputs','Disturbance inputs'};
amps={'1','pi/18','pi/18','pi/18','1','1';'2','0.1','0.1','0.03','1','1'};
models={'Single','Cascade'};ids=j;if j==3,ids=[1 2];end
if j==3,x=-130;y=620;else,x=-155;y=775;if j==2,y=1015;end;end
for kind=1:2
 x0=x+(kind-1)*470;
 name=kinds{kind};sub=[m '/' name];
 add(m,'SubSystem',name,[x0 y x0+150 y+175]);
 scope(m,modes{kind},[x0+260 y x0+330 y+175],titles,[2 3]);
 for i=1:6
  h=115*i;
  n=ax{i};
  add(sub,'Step',n,[25 h-16 57 h+16],'Time',num2str(kind-1),'Before','0','After',amps{kind,i},'SampleTime','0');
  row=['Test ' n];u=[sub '/' row];
  add(sub,'SubSystem',row,[175 h-38 325 h+38]);
  add(u,'Inport','Input',[25 75 55 89]);
  mask=zeros(1,6);mask(i)=1;
  add(u,'Gain','Axis',[115 65 230 100],'Gain',mat2str(mask));
  wire(u,'Input/1','Axis/1');
  add(u,'Constant','Zero',[125 200 215 230],'Value','zeros(1,6)');
  src={'Axis/1','Zero/1'};if kind==2,src=fliplr(src);end
  lines={};
  if kind==1,lines={'Input/1'};end
  for id=ids
   label=models{id};b=[u '/' label];v=60+235*(id-1);
   if kind==1 && i==1
    add(u,'SubSystem',label,[315 v 450 v+160]);flight(b,id==2,true);
   else
    base=[m '/Step inputs/Test Z/' label];
    add_block(base,b,'Position',[315 v 450 v+160]);
   end
   if ismember(i,2:4)
    set_param([b '/Tilt X'],'Gain','0');set_param([b '/Tilt Y'],'Gain','0');
   else
    set_param([b '/Tilt X'],'Gain','1');set_param([b '/Tilt Y'],'Gain','-1');
   end
   wire(u,src{1},[label '/1']);wire(u,src{2},[label '/2']);
   pick=['Read ' label];
   add(u,'Gain',pick,[520 v 635 v+30],'Gain',mat2str(mask),'Multiplication','Matrix(K*u)');
   wire(u,[label '/1'],[pick '/1']);lines{end+1}=[pick '/1'];
   for t=2:5
    term=sprintf('unused%d_%d',id,t);a=v+t*31;
    add(u,'Terminator',term,[525 a 540 a+15],'ShowName','off');wire(u,sprintf('%s/%d',label,t),[term '/1']);
   end
  end
  srcOut=lines{1};
  if numel(lines)>1
   add(u,'Mux','Curves',[695 65 700 230],'Inputs',num2str(numel(lines)));
   for k=1:numel(lines),wire(u,lines{k},sprintf('Curves/%d',k));end
   srcOut='Curves/1';
  end
  if ismember(i,2:4)
   add(u,'Gain','Degrees',[755 125 815 160],'Gain','180/pi');wire(u,srcOut,'Degrees/1');srcOut='Degrees/1';
  end
  add(u,'Outport','Response',[870 135 900 149]);wire(u,srcOut,'Response/1');
  wire(sub,[n '/1'],[row '/1']);
  add(sub,'Outport',['out' n],[460 h-7 490 h+7]);wire(sub,[row '/1'],['out' n '/1']);
  log=sprintf('trial%d_%d',kind,i);
  add(sub,'ToWorkspace',log,[355 h+25 440 h+50],'VariableName',log,'SaveFormat','Array','MaxDataPoints','inf','ShowName','off');
  wire(sub,[row '/1'],[log '/1']);
  wire(m,sprintf('%s/%d',name,i),sprintf('%s/%d',modes{kind},i));
 end
 fprintf('%s ready in %s\n',name,m);
end
end

function flight(s,cas,nested)
if nested
 add(s,'Inport','Reference',[35 85 65 105]);
 add(s,'Inport','Wind switch',[830 480 860 500]);
end
ax={'Z','Roll','Pitch','Yaw','X','Y'};
inputStage(s,cas,ax);
add(s,'Mux','Control',[650 55 655 335],'Inputs','4','ShowName','off');
for i=1:6
 n=ax{i};y=80+90*(i-1);num=num2str(i);
 a=sprintf('Axis errors/%d',i+cas*(i-1));pid=['PID ' n];
 if cas
  add(s,'Gain',['P ' n],[383 y-20 423 y+10],'Gain',['Ko(' num ')'],'ShowName','off');
  add(s,'Saturate',['Limit ' n],[439 y-20 465 y+10],'UpperLimit',['rmax(' num ')'],'LowerLimit',['-rmax(' num ')'],'ShowName','off');
  wire(s,a,['P ' n '/1']);wire(s,['P ' n '/1'],['Limit ' n '/1']);
  a=['Limit ' n '/1'];
  add_pid('PID Controller (2DOF)',[s '/' pid],[535 y-23 615 y+23],'b','1','c','0');
  wire(s,sprintf('Axis errors/%d',2*i),[pid '/2']);suffix='r';
  if ~nested
   tag=['r' num];
   add(s,'Goto',['to ' tag],[412 y+26 460 y+48],'Orientation','left','GotoTag',tag,'ShowName','off');
   wire(s,a,['to ' tag '/1']);
  end
 else
  add_pid('PID Controller',[s '/' pid],[445 y-23 535 y+23]);suffix='';
 end
 set_param([s '/' pid],'P',['Kp' suffix '(' num ')'],'I',['Ki' suffix '(' num ')'],'D',['Kd' suffix '(' num ')'],'UpperSaturationLimit',['umax(' num ')'],'LowerSaturationLimit',['-umax(' num ')']);
 wire(s,a,[pid '/1']);
 if i<=4
  wire(s,[pid '/1'],sprintf('Control/%d',i));
 else
  tag='Pitch demand';g='1-att_mode';
  if i==6,tag='Roll demand';g='-(1-att_mode)';end
  add(s,'Gain',['Tilt ' n],[635 y-17 720 y+17],'Gain',g,'ShowName','off');
  wire(s,[pid '/1'],['Tilt ' n '/1']);send(s,tag,['Tilt ' n '/1'],750,y);
 end
end
% The same propulsion, rigid body and measurements are used in both models.
unit(s,'Mixer',[710 165 800 225],@build_mixer);
unit(s,'Motors',[850 165 940 225],@build_motors);
unit(s,'Quadcopter',[1000 155 1135 275],@build_quad);
unit(s,'Sensors',[1200 155 1300 275],@build_sensors);
for n={'Rotation','Euler angles','Translation'},tidy([s '/Quadcopter/' n{1}]);end
tidy([s '/Quadcopter']);tidy([s '/Sensors']);
wire(s,'Control/1','Mixer/1');wire(s,'Mixer/1','Motors/1');
wire(s,'Motors/1','Quadcopter/1');wire(s,'Wind switch/1','Quadcopter/2');
wire(s,'Quadcopter/1','Sensors/1');wire(s,'Quadcopter/2','Sensors/2');
send(s,'position','Sensors/1',1340,185);
if cas
 send(s,'velocity','Sensors/2',1340,245);
else
 add(s,'Terminator','Unused rate',[1340 235 1360 255],'ShowName','off');wire(s,'Sensors/2','Unused rate/1');
end
signals={'Quadcopter/1','Quadcopter/2','Motors/1',sprintf('Axis errors/%d',7+6*cas),sprintf('Axis errors/%d',8+6*cas)};
labels={'pos','rate','thrust','rollRef','pitchRef'};
for i=1:5
 if i<4,x=1350;y=270+i*45;else,x=400;y=621+(i-4)*65;end
 send(s,labels{i},signals{i},x,y);
end
if nested
 for i=1:5
  y=480+55*i;receive(s,labels{i},1350,y);
  add(s,'Outport',['out_' labels{i}],[1480 y-7 1510 y+7]);
  wire(s,[labels{i} '/1'],['out_' labels{i} '/1']);
 end
else
 send(s,'ref','Reference/1',65,15);
 displays(s,{},985,465);
 if cas
  titleList={'Z speed (m/s)','Roll (deg/s)','Pitch (deg/s)','Yaw (deg/s)','X speed (m/s)','Y speed (m/s)'};
  scope(s,'Inner loop',[755 637 820 847],titleList,[2 3]);
  add(s,'From','Measured rates',[210 745 295 769],'GotoTag','velocity','ShowName','off');
  add(s,'SubSystem','Rate pairs',[375 745 515 955]);
  q=[s '/Rate pairs'];
  add(q,'Inport','Measured',[35 300 65 314]);
  split(q,'Rate feedback','Measured/1',110,40);
  wire(s,'Measured rates/1','Rate pairs/1');
  set_param([s '/Inner loop'],'Position',[715 745 780 955]);
  for i=1:6
   tag=['r' num2str(i)];h=790+30*(i-1);receive(s,tag,210,h);

   name=['cmd' ax{i}];add(q,'Inport',name,[170 i*90-30 200 i*90-16]);
   wire(s,[tag '/1'],sprintf('Rate pairs/%d',i+1));
   pair(q,i,{[name '/1'],sprintf('Rate feedback/%d',i)},ismember(i,2:4));
   wire(s,sprintf('Rate pairs/%d',i),sprintf('Inner loop/%d',i));
  end
  tidy(q);
 end
end
set_param(s,'ZoomFactor','70');
end

function inputStage(s,cas,ax)
% Each output is a scalar. Cascade pairs each error with its measured rate.
u=[s '/Axis errors'];
add(s,'SubSystem','Axis errors',[180 35 335 665]);
names={'Reference','Measured','Roll cmd','Pitch cmd','Rates'};
tags={'','position','Roll demand','Pitch demand','velocity'};
for j=1:4+cas
 y=round(35+630*(j-.5)/(4+cas));
 add(u,'Inport',names{j},[30 110*j 60 110*j+14]);
 if j==1
  if strcmp(get_param([s '/Reference'],'BlockType'),'Inport'),set_param([s '/Reference'],'Position',[40 y-10 70 y+10]);end;src='Reference/1';
 else
  receive(s,tags{j},30,y);src=[tags{j} '/1'];
 end
 wire(s,src,sprintf('Axis errors/%d',j));
end
split(u,'Targets','Reference/1',115,35);
split(u,'Feedback','Measured/1',185,65);
if cas,split(u,'Speeds','Rates/1',545,80);end
for i=1:6
 y=90*i;n=ax{i};r=sprintf('Targets/%d',i);
 if i==2 || i==3
  add(u,'Sum',[n ' target'],[300 y-30 325 y-5],'Inputs','++','IconShape','rectangular');
  wire(u,r,[n ' target/1']);wire(u,[n ' cmd/1'],[n ' target/2']);r=[n ' target/1'];
 end
 add(u,'Sum',['Error ' n],[420 y-12 445 y+12],'IconShape','rectangular','Inputs','+-');
 wire(u,r,['Error ' n '/1']);wire(u,sprintf('Feedback/%d',i),['Error ' n '/2']);
 add(u,'Outport',['e' n],[640 y-7 670 y+7]);wire(u,['Error ' n '/1'],['e' n '/1']);
 if cas
  add(u,'Outport',['v' n],[640 y+32 670 y+46]);wire(u,sprintf('Speeds/%d',i),['v' n '/1']);
 end
end
for j=2:3
 n=ax{j};add(u,'Outport',[n ' ref'],[640 550+j*50 670 564+j*50]);wire(u,[n ' target/1'],[n ' ref/1']);
end
tidy(u)
end

function displays(s,models,x,y)
count=max(1,numel(models));
sub=[s '/Signals'];
add(s,'SubSystem','Signals',[x y x+120 y+360]);
names={'ref','pos','rate','thrust','rollRef','pitchRef'};
in=0;
for j=1:count
 for i=1+(j>1):6
  in=in+1;name=[names{i} num2str(j)];
  add(sub,'Inport',name,[20 45*in 50 45*in+14]);
  if isempty(models)
   receive(s,names{i},x-105,y+30+60*(in-1));a=[names{i} '/1'];
  elseif i==1,a='Reference/1';
  else,a=sprintf('%s/%d',models{j},i-1);end
  wire(s,a,sprintf('Signals/%d',in));
  if i<=2
   len=6;
   add(sub,'Demux',['split' name],[120 45*in 125 45*in+35],'Outputs',num2str(len));
   wire(sub,[name '/1'],['split' name '/1']);
  end
  if i==2 || i==4 || i==3
   add(sub,'ToWorkspace',['log_' name],[210 45*in 300 45*in+25],'VariableName',name,'SaveFormat','Array','MaxDataPoints','inf');
   wire(sub,[name '/1'],['log_' name '/1']);
  end
 end
end
for i=2:3
 add(sub,'Terminator',sprintf('unused%d',i),[200 i*22 220 i*22+15]);wire(sub,sprintf('splitref1/%d',i),sprintf('unused%d/1',i));
end
titles={'Z (m)','Roll (deg)','Pitch (deg)','Yaw (deg)','X (m)','Y (m)'};
for i=1:6
 a={sprintf('splitref1/%d',i)};
 if i==2 || i==3,a={};end
 for j=1:count
  if i==2,a{end+1}=sprintf('rollRef%d/1',j);elseif i==3,a{end+1}=sprintf('pitchRef%d/1',j);end
  a{end+1}=sprintf('splitpos%d/%d',j,i);
 end
 pair(sub,i,a,ismember(i,2:4));
end
for j=1:count
 motor=sprintf('T%d',j);speed=sprintf('pqr%d',j);k=550+140*j;
 add(sub,'Outport',motor,[735 k 765 k+15]);wire(sub,sprintf('thrust%d/1',j),[motor '/1']);
 pick=sprintf('Angular%d',j);
 add_block('simulink/Signal Routing/Selector',[sub '/' pick],'Position',[400 k+50 450 k+85]);set_param([sub '/' pick],'NumberOfDimensions','1','InputPortWidth','6','IndexParamArray',{'[2 3 4]'});
 wire(sub,sprintf('rate%d/1',j),[pick '/1']);
 add(sub,'Gain',['deg' pick],[515 k+50 580 k+85],'Gain','180/pi');
 wire(sub,[pick '/1'],['deg' pick '/1']);
 add(sub,'Outport',speed,[735 k+55 765 k+70]);wire(sub,['deg' pick '/1'],[speed '/1']);
end
for j=1:count
 for i=1:2
  name=sprintf('path%d_%d',j,i);k=900+100*j+i*40;add(sub,'Outport',name,[730 k 760 k+15]);
  wire(sub,sprintf('splitpos%d/%d',j,4+i),[name '/1']);
 end
end
tidy(sub);
scope(s,'All axes together',[x+200 y x+265 y+155],titles,[2 3]);
for i=1:6,wire(s,sprintf('Signals/%d',i),sprintf('All axes together/%d',i));end
for j=1:count
 lab='';if count==2,lab=[models{j} ' '];end
 for i=1:2
  names2={'Motor thrust','Angular rates'};n=[lab names2{i}];h=y+185+135*(j-1)+65*(i-1);xx=x+195;
  t={'T1 to T4 (N)','p, q, r (deg/s)'};
  scope(s,n,[xx h xx+50 h+40],{[lab t{i}]},[1 1]);
  wire(s,sprintf('Signals/%d',4+2*j+i),[n '/1']);
 end
end
for j=1:count
 lab='';if count==2,lab=[models{j} ' '];end
 n=[lab 'XY path'];h=y+340+125*(count-1);xx=x+175+155*(j-1);
 add_block('simulink/Sinks/XY Graph',[s '/' n],'Position',[xx h xx+70 h+60]);
 for i=1:2,wire(s,sprintf('Signals/%d',6+2*count+2*(j-1)+i),sprintf('%s/%d',n,i));end
end
end

function pair(s,i,a,deg)
b=['Set' num2str(i)];y=75*i;
add(s,'Mux',b,[410 y 415 y+40],'Inputs',num2str(numel(a)));
for j=1:numel(a),wire(s,a{j},sprintf('%s/%d',b,j));end
v=[b '/1'];
if deg
 add(s,'Gain',['deg' b],[480 y 540 y+30],'Gain','180/pi');wire(s,v,['deg' b '/1']);v=['deg' b '/1'];
end
labels={'Z','Roll','Pitch','Yaw','X','Y'};add(s,'Outport',labels{i},[730 y 760 y+15]);wire(s,v,[labels{i} '/1']);
end
function split(s,n,a,x,y)
add(s,'Demux',n,[x y x+5 y+540],'Outputs','6','ShowName','off');wire(s,a,[n '/1']);
end
function send(s,n,a,x,y)
add(s,'Goto',['to ' n],[x y-12 x+95 y+12],'GotoTag',strrep(n,' ','_'),'ShowName','off');wire(s,a,['to ' n '/1']);
end
function receive(s,n,x,y)
add(s,'From',n,[x y-12 x+85 y+12],'GotoTag',strrep(n,' ','_'),'ShowName','off');
end
function unit(s,n,p,fn)
add(s,'SubSystem',n,p);fn([s '/' n]);
end
function scope(s,n,p,t,layout)
b=[s '/' n];add_block('simulink/Sinks/Scope',b,'Position',p,'NumInputPorts',num2str(numel(t)));
q=get_param(b,'ScopeConfiguration');
q.LayoutDimensions=layout;q.AxesScaling='Auto';q.TimeSpan='Auto';
q.DataLoggingLimitDataPoints=false;
for i=1:numel(t),q.ActiveDisplay=i;q.Title=t{i};q.ShowGrid=true;end
end


function add(sys, type, name, pos, varargin)
add_block(['built-in/' type],[sys '/' name],'Position',pos,varargin{:});
end

function wire(sys, from, to)
add_line(sys, from, to, 'autorouting','on');
end

function tidy(sys)
% Automatic layout (only changes how the diagram looks)
old = warning('off','all');      % hide the harmless layout warning
try, Simulink.BlockDiagram.arrangeSystem(sys); catch, end
warning(old);
end

function add_pid(lib, path, pos, varargin)
% Simulink PID block with derivative filter 1/(tau_f*s+1), output limit and
% anti-windup (the integrator stops while the output is at its limit)
add_block(['simulink/Continuous/' lib], path, 'Position', pos);
set_param(path,'Controller','PID');
if ~isempty(varargin),set_param(path, varargin{:});end
set_param(path,'N','1/tau_f','LimitOutput','on');
set_param(path,'AntiWindupMode','clamping');
end

function build_mixer(sys)
% Adds the hover weight and converts [dU tau_x tau_y tau_z] to 4 thrusts
add(sys,'Inport','u',[20 50 50 70]);
add(sys,'Constant','Hover weight',[20 110 90 140],'Value','[m*g 0 0 0]');
add(sys,'Sum','Add',[130 50 160 110],'Inputs','++');
add(sys,'Gain','Inverse mixer',[200 55 290 105],'Gain','Binv','Multiplication','Matrix(K*u)');
add(sys,'Saturate','Thrust limit',[330 60 380 100],'UpperLimit','Tmax','LowerLimit','0');
add(sys,'Outport','T_cmd',[420 70 450 90]);
wire(sys,'u/1','Add/1');  wire(sys,'Hover weight/1','Add/2');
wire(sys,'Add/1','Inverse mixer/1');  wire(sys,'Inverse mixer/1','Thrust limit/1');
wire(sys,'Thrust limit/1','T_cmd/1');
end

function build_motors(sys)
% Four first-order lags 1/(tm*s+1), starting at hover thrust
lag(sys,'T_cmd','T','1/tm','m*g/4*ones(1,4)','');
end

function lag(sys, inname, outname, gain, ic, tag)
add(sys,'Inport',inname,[20 50 50 70]);
add(sys,'Sum',['Sum' tag],[90 45 120 75],'Inputs','+-');
add(sys,'Gain',['Rate' tag],[150 45 200 75],'Gain',gain);
add(sys,'Integrator',['Integrator' tag],[230 45 270 75],'InitialCondition',ic);
add(sys,'Outport',outname,[320 50 350 70]);
wire(sys,[inname '/1'],['Sum' tag '/1']);
wire(sys,['Sum' tag '/1'],['Rate' tag '/1']);
wire(sys,['Rate' tag '/1'],['Integrator' tag '/1']);
wire(sys,['Integrator' tag '/1'],['Sum' tag '/2']);
wire(sys,['Integrator' tag '/1'],[outname '/1']);
end

function build_sensors(sys)
% First-order sensor filters, plus optional white noise on p, q, r
lag(sys,'pos','pos_m','1/tau_f','zeros(1,6)',' pos');
add(sys,'Inport','rate',[20 150 50 170]);
add(sys,'RandomNumber','Noise',[20 210 60 240],'Mean','zeros(1,6)','Variance','ones(1,6)', ...
    'Seed','[1 2 3 4 5 6]','SampleTime','0.001');
add(sys,'Gain','Noise level',[90 210 160 240],'Gain','gyro_noise*[0 1 1 1 0 0]');
add(sys,'Sum','Sum rate',[190 145 220 195],'Inputs','++-');
add(sys,'Gain','Rate gain',[250 150 300 180],'Gain','1/tau_f');
add(sys,'Integrator','Integrator rate',[330 150 370 180],'InitialCondition','zeros(1,6)');
add(sys,'Outport','rate_m',[420 155 450 175]);
wire(sys,'Noise/1','Noise level/1');
wire(sys,'rate/1','Sum rate/1');  wire(sys,'Noise level/1','Sum rate/2');
wire(sys,'Sum rate/1','Rate gain/1');  wire(sys,'Rate gain/1','Integrator rate/1');
wire(sys,'Integrator rate/1','Sum rate/3');  wire(sys,'Integrator rate/1','rate_m/1');
end

function build_quad(sys)
% Nonlinear Newton-Euler model
% pos = [z phi theta psi x y],  rate = [vz p q r vx vy]
add(sys,'Inport','T',[20 60 50 80]);
add(sys,'Inport','Dist',[20 160 50 180]);
add(sys,'Gain','Forces and torques',[90 50 190 90],'Gain','Bmix','Multiplication','Matrix(K*u)');
add(sys,'SubSystem','Rotation',[250 130 350 200]);
add(sys,'SubSystem','Euler angles',[400 130 500 200]);
add(sys,'SubSystem','Translation',[550 50 650 140]);
fcn_block([sys '/Rotation'],{'F','D','w'},[4 6 3], ...
   {'p_dot','((Iy-Iz)*Iscale*u(12)*u(13)+u(2)+u(6))/(Ix*Iscale)'; ...
    'q_dot','((Iz-Ix)*Iscale*u(11)*u(13)+u(3)+u(7))/(Iy*Iscale)'; ...
    'r_dot','((Ix-Iy)*Iscale*u(11)*u(12)+u(4)+u(8))/(Iz*Iscale)'});
fcn_block([sys '/Euler angles'],{'w','ang'},[3 3], ...
   {'phi_dot','u(1)+(u(2)*sin(u(4))+u(3)*cos(u(4)))*tan(u(5))'; ...
    'theta_dot','u(2)*cos(u(4))-u(3)*sin(u(4))'; ...
    'psi_dot','(u(2)*sin(u(4))+u(3)*cos(u(4)))/cos(u(5))'});
tr = [sys '/Translation'];
fcn_block(tr,{'F','D','ang'},[4 6 3], ...
   {'x_ddot','(u(1)*(cos(u(13))*sin(u(12))*cos(u(11))+sin(u(13))*sin(u(11)))+u(9))/m'; ...
    'y_ddot','(u(1)*(sin(u(13))*sin(u(12))*cos(u(11))-cos(u(13))*sin(u(11)))+u(10))/m'; ...
    'z_ddot','(u(1)*cos(u(12))*cos(u(11))+u(5))/m-g'});
% Second integration: velocity [vx vy vz] -> position [x y z]
add(tr,'Integrator','Position',[520 120 560 150],'InitialCondition','zeros(1,3)');
add(tr,'Outport','xyz',[620 125 650 145]);
wire(tr,'Integrator/1','Position/1');  wire(tr,'Position/1','xyz/1');
% Collect the outputs
add(sys,'Demux','Split v',[700 40 705 100],'Outputs','3');
add(sys,'Demux','Split p',[700 120 705 180],'Outputs','3');
add(sys,'Mux','Join pos',[780 110 785 200],'Inputs','[1 3 1 1]');
add(sys,'Mux','Join rate',[780 20 785 100],'Inputs','[1 3 1 1]');
add(sys,'Outport','pos',[840 145 870 165]);
add(sys,'Outport','rate',[840 50 870 70]);
wire(sys,'T/1','Forces and torques/1');
wire(sys,'Forces and torques/1','Rotation/1');  wire(sys,'Dist/1','Rotation/2');
wire(sys,'Rotation/1','Rotation/3');
wire(sys,'Rotation/1','Euler angles/1');  wire(sys,'Euler angles/1','Euler angles/2');
wire(sys,'Forces and torques/1','Translation/1');  wire(sys,'Dist/1','Translation/2');
wire(sys,'Euler angles/1','Translation/3');
wire(sys,'Translation/1','Split v/1');  wire(sys,'Translation/2','Split p/1');
wire(sys,'Split p/3','Join pos/1');   wire(sys,'Euler angles/1','Join pos/2');
wire(sys,'Split p/1','Join pos/3');   wire(sys,'Split p/2','Join pos/4');
wire(sys,'Split v/3','Join rate/1');  wire(sys,'Rotation/1','Join rate/2');
wire(sys,'Split v/1','Join rate/3');  wire(sys,'Split v/2','Join rate/4');
wire(sys,'Join pos/1','pos/1');  wire(sys,'Join rate/1','rate/1');
end

function fcn_block(sys, ins, widths, eq)
% inputs -> Mux -> one equation block per state -> Mux -> Integrator
n = numel(ins);  h = 60;
add(sys,'Mux','Inputs',[120 30 125 30+h*n],'Inputs',mat2str(widths));
for i = 1:n
    add(sys,'Inport',ins{i},[30 20+h*i-h 60 40+h*i-h]);
    wire(sys,[ins{i} '/1'],sprintf('Inputs/%d',i));
end
add(sys,'Mux','Join',[380 30 385 210],'Inputs','3');
for i = 1:3
    add(sys,'Fcn',eq{i,1},[170 h*i-30 340 h*i],'Expr',eq{i,2});
    wire(sys,'Inputs/1',[eq{i,1} '/1']);
    wire(sys,[eq{i,1} '/1'],sprintf('Join/%d',i));
end
add(sys,'Integrator','Integrator',[420 100 460 130],'InitialCondition','zeros(1,3)');
add(sys,'Outport','out',[520 60 550 80]);
wire(sys,'Join/1','Integrator/1');  wire(sys,'Integrator/1','out/1');
end






