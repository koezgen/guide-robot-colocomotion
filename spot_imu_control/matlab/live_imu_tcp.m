function sessionDir = live_imu_tcp(host, tcpPort, outputDir, readyFile, stopFile)
% LIVE_IMU_TCP Broker-fed MPU6050 viewer, stationary gyro calibration.
% live_imu_tcp("127.0.0.1",7101)    Start imu_broker first.
% Base MATLAB R2019b+; no Arduino, robotics or sensor-fusion toolbox needed.
% TCP 7101: validated 11-column receiver CSV; baud belongs to the broker.
% Assumes +/-2g and +/-250deg/s. Change constants below if TX differs.
% Acquisition/fusion/logging process EVERY valid received sample; rendering
% targets 60 Hz for pose and 2 Hz for optional time plots. Logical branches.
% Optional 30ms quaternion display smoothing never changes fusion or logs.
% Received broker bytes, valid CSV and viewer orientation are recorded.
% Broker rejects malformed serial lines; stream.txt is NOT a raw serial capture.
% Python controller estimates are authoritative for control; this UI estimates separately.
% No Spot connection, commands, or observer implementation in this stage.
% Calibration requires a physically stationary sensor for 5 seconds.
% Slow constant rotation is not distinguishable from bias using this test.
% Quaternion [w x y z] maps body vectors to right-handed Z-up world frame.
% Euler convention: R=Rz(yaw)*Ry(pitch)*Rx(roll); yaw is relative and drifts.
if nargin<1 || isempty(host), host="127.0.0.1"; end
if nargin<2 || isempty(tcpPort), tcpPort=7101; end
if nargin<3, outputDir=fullfile(pwd,'imu_live_records'); end
if nargin<4, readyFile=""; end
if nargin<5, stopFile=""; end
ACC_SCALE=16384; GYRO_SCALE=131; CAL_SECONDS=5; DISPLAY_SECONDS=15;
POSE_FPS=60; CHART_FPS=2; DISPLAY_TAU=.030;
if ~isfolder(outputDir), mkdir(outputDir); end
[~,id]=fileparts(tempname(outputDir));
sessionDir=fullfile(outputDir,['live_' datestr(now,'yyyymmdd_HHMMSS') '_' id]);
mkdir(sessionDir);
serialFile=fopen(fullfile(sessionDir,'stream.txt'),'wb');
rawFile=fopen(fullfile(sessionDir,'raw.csv'),'w');
poseFile=fopen(fullfile(sessionDir,'orientation.csv'),'w');
s=[]; fig=[]; stop=false;
fileGuard=makeFileGuard([serialFile rawFile poseFile]); %#ok<NASGU>
if any([serialFile rawFile poseFile]<0), error('Cannot create recording files.'); end
fprintf(rawFile,['pc_read_s,seq,sample_us,rx_us,ax_raw,ay_raw,az_raw,' ...
    'gx_raw,gy_raw,gz_raw,temp_raw,rx_queue_drops\n']);
fprintf(poseFile,['pc_read_s,seq,sample_us,calibration_id,valid,' ...
    'ax_g,ay_g,az_g,gx_corrected_dps,gy_corrected_dps,gz_corrected_dps,' ...
    'roll_deg,pitch_deg,relative_yaw_deg,qw,qx,qy,qz,' ...
    'bias_x_dps,bias_y_dps,bias_z_dps,temp_c,accel_weight\n']);

% State owned by the processing branch; the viewer only reads it.
calibrated=false; bias=[NaN NaN NaN]; gref=1; q=[1 0 0 0];
cal=[]; calId=1; sensorTime=0; prevUs=[]; prevSeq=[]; prevOmega=[];
lastYaw=0; continuousYaw=0; reason='Hold sensor still for 5 seconds';
pending=uint8([]); lastPacketHost=-Inf; lastRender=-Inf;
lastChart=-Inf; displayQ=[]; displayHost=NaN; previousMode=[0 0];
frameCount=0; displayFps=0; drawMs=0; lastStatus=-Inf; lastPlaneLimits=[];
received=0; invalidLines=0; queueDrops=0; rateCount=0; rateHost=0; rxHz=0;
latest=struct('a',[NaN NaN NaN],'w',[NaN NaN NaN],'rpy',[NaN NaN NaN], ...
    'R',eye(3),'temp',NaN,'weight',0);
% Bounded display history: time, accel(3), gyro(3), Euler(3).
H=nan(3000,10); hHead=0; hCount=0;

fig=figure('Name','Live IMU telemetry','NumberTitle','off','Color','w', ...
    'Position',[60 60 1350 850],'CloseRequestFcn',@requestStop);
figureGuard=makeHandleGuard(fig); %#ok<NASGU>
set(fig,'GraphicsSmoothing','off');
uicontrol(fig,'Style','pushbutton','String','STOP + SAVE','Units','normalized', ...
    'Position',[.015 .945 .10 .04],'Callback',@requestStop);
uicontrol(fig,'Style','pushbutton','String','Recalibrate','Units','normalized', ...
    'Position',[.125 .945 .10 .04],'Callback',@requestCalibration);
uicontrol(fig,'Style','text','String','Plane','Units','normalized', ...
    'Position',[.25 .95 .04 .025],'BackgroundColor','w');
planeMenu=uicontrol(fig,'Style','popupmenu','String',{'XY','XZ','YZ'}, ...
    'Units','normalized','Position',[.29 .948 .065 .035]);
sourceMenu=uicontrol(fig,'Style','popupmenu', ...
    'String',{'Orientation axes','Acceleration (body)','Gyroscope (body)'}, ...
    'Units','normalized','Position',[.37 .948 .18 .035]);
status=uicontrol(fig,'Style','text','String',reason,'Units','normalized', ...
    'Position',[.57 .92 .415 .065],'BackgroundColor','w','HorizontalAlignment','left');
colors=[.12 .4 .8; .85 .25 .15; .18 .65 .3];
chartPanel=uipanel(fig,'Units','normalized','Position',[0 .04 .58 .87], ...
    'BorderType','none','BackgroundColor','w','Visible','off');
numbers=uicontrol(fig,'Style','text','Units','normalized', ...
    'Position',[.045 .25 .49 .55],'BackgroundColor','w', ...
    'HorizontalAlignment','left','FontSize',18,'String','Waiting for telemetry...');
fastBox=uicontrol(fig,'Style','checkbox','String','3D focus (hide time plots)', ...
    'Value',1,'Units','normalized','Position',[.045 .015 .40 .035], ...
    'BackgroundColor','w','Callback',@toggleCharts);
chartAxes=gobjects(3,1); chartLines=gobjects(3,3);
titles={'Roll / pitch / relative yaw','Acceleration including gravity','Gyroscope (raw until calibrated)'};
units={'deg','g','deg/s'};
names={{'Roll','Pitch','Yaw'},{'X','Y','Z'},{'X','Y','Z'}};
for j=1:3
    chartAxes(j)=axes('Parent',chartPanel,'Position',[.12 .75-(j-1)*.32 .83 .19]);
    hold(chartAxes(j),'on');grid(chartAxes(j),'on');
    for k=1:3
        chartLines(j,k)=plot(chartAxes(j),NaN,NaN,'Color',colors(k,:),'LineWidth',1.1);
    end
    title(chartAxes(j),titles{j});ylabel(chartAxes(j),units{j});
    xlabel(chartAxes(j),'Seconds before latest display');
    xlim(chartAxes(j),[-DISPLAY_SECONDS 0]);
    ranges=[-180 180;-2 2;-250 250];ylim(chartAxes(j),ranges(j,:));
    legend(chartAxes(j),names{j},'Location','northwest','Orientation','horizontal');
end
ax3=axes('Parent',fig,'Position',[.64 .53 .31 .34]);
hold(ax3,'on');grid(ax3,'on');axis(ax3,'equal');view(ax3,35,25);
xlim(ax3,[-1.4 1.4]);ylim(ax3,[-1.4 1.4]);zlim(ax3,[-1.4 1.4]);
xlabel(ax3,'World X');ylabel(ax3,'World Y');zlabel(ax3,'World Z (up)');
title(ax3,'Sensor orientation (estimated)');
vertices=[-1 -.5 -.12;1 -.5 -.12;1 .5 -.12;-1 .5 -.12; ...
    -1 -.5 .12;1 -.5 .12;1 .5 .12;-1 .5 .12];
faces=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
body=patch(ax3,'Vertices',vertices,'Faces',faces,'FaceColor',[.4 .65 .85], ...
    'FaceAlpha',1,'EdgeColor',[.2 .3 .4],'Visible','off');
basis=gobjects(3,1);
for k=1:3
    basis(k)=plot3(ax3,NaN,NaN,NaN,'Color',colors(k,:),'LineWidth',2.5);
end
ax2=axes('Parent',fig,'Position',[.65 .12 .30 .29]);
hold(ax2,'on');grid(ax2,'on');axis(ax2,'equal');
projection=gobjects(3,1);
for k=1:3
    projection(k)=plot(ax2,NaN,NaN,'-o','Color',colors(k,:),'LineWidth',2,'MarkerSize',4);
end
planeLegend=legend(ax2,{'Body X','Body Y','Body Z'},'Location','northoutside','Orientation','horizontal');
smoothBox=uicontrol(fig,'Style','checkbox','String','Smooth display (30 ms)', ...
    'Value',1,'Units','normalized','Position',[.65 .025 .30 .035],'BackgroundColor','w');
s=tcpclient(host,tcpPort,'Timeout',1); % Sole serial owner is imu_broker
serialGuard=makeHandleGuard(s); %#ok<NASGU>
if strlength(string(readyFile))>0
    rf=fopen(readyFile,'w');
    if rf<0, error('Cannot write MATLAB readiness marker'); end
    fprintf(rf,'ready\n'); fclose(rf);
end
clock=tic;
fprintf('Live session: %s\nKeep the sensor STILL until CALIBRATED.\n',sessionDir);
fprintf('STOP + SAVE or Ctrl+C closes the TCP connection and files.\n');
while ~stop && isgraphics(fig)
    if strlength(string(stopFile))>0 && isfile(stopFile), stop=true; break; end
    count=s.NumBytesAvailable;
    if count>0
        bytes=reshape(uint8(read(s,count,'uint8')),1,[]);
        host=toc(clock);
        fwrite(serialFile,bytes,'uint8');
        pending=[pending bytes]; %#ok<AGROW>
        ends=find(pending==10); start=1;
        for e=1:numel(ends)
            txt=strtrim(char(pending(start:ends(e)-1)));start=ends(e)+1;
            if isempty(txt),continue;end
            if txt(1)=='#'
                % Receiver reboot starts a new calibration/reference.
                if contains(txt,'imu_csv_v1') && received>0
                    resetCalibration('Receiver restarted: hold still');prevUs=[];prevSeq=[];
                end
                continue;
            end
            parts=strsplit(txt,',','CollapseDelimiters',false);
            good=numel(parts)==11;
            if good,good=all(cellfun(@(x)~isempty(regexp(x,'^-?\d+$','once')),parts));end
            if good
                v=str2double(parts);
                good=all(isfinite(v))&&all(v([1:3 11])>=0)&&all(v([1:3 11])<=2^32-1) ...
                    &&all(v(4:10)>=-32768)&&all(v(4:10)<=32767);
            end
            if ~good,invalidLines=invalidLines+1;continue;end
            fprintf(rawFile,'%.6f,%s\n',host,txt);
            processSample(v,host);
        end
        pending=pending(start:end);
        if numel(pending)>4096,pending=uint8([]);invalidLines=invalidLines+1;end
    end
    host=toc(clock);
    if host-rateHost>=1
        rxHz=rateCount/(host-rateHost);displayFps=frameCount/(host-rateHost);
        rateCount=0;frameCount=0;rateHost=host;
    end
    if host-lastRender>=1/POSE_FPS
        paintClock=tic;
        render(host);lastRender=host;
        drawnow; % Do not use limitrate here: it imposes a 20 FPS ceiling.
        drawMs=.8*drawMs+.2*(1000*toc(paintClock));
        frameCount=frameCount+1;
    end
    if count==0,pause(.001);end
end
fprintf('Saved %d valid raw packets. Session: %s\n',received,sessionDir);

    function processSample(v,host)
        received=received+1;rateCount=rateCount+1;lastPacketHost=host;queueDrops=v(11);
        a=v(4:6)/ACC_SCALE;w=v(7:9)/GYRO_SCALE;temp=v(10)/340+36.53;
        delta=0;duplicate=false;
        if ~isempty(prevUs)
            delta=mod(v(2)-prevUs,2^32)/1e6;
            step=mod(v(1)-prevSeq,2^32);
            duplicate=step==0;
            if ~duplicate && (delta<=0 || delta>.1 || step>=2^31)
                resetCalibration('Discontinuity: hold still to recalibrate');delta=0;
            end
        end
        prevUs=v(2);prevSeq=v(1);sensorTime=sensorTime+delta;
        correction=0;valid=false;rpy=[NaN NaN NaN];qLog=nan(1,4);wc=[NaN NaN NaN];
        if ~duplicate
            if ~calibrated
                cal=[cal;sensorTime a w]; %#ok<AGROW>
                cal=cal(cal(:,1)>=sensorTime-CAL_SECONDS-.05,:);
                if size(cal,1)>700,cal=cal(end-699:end,:);end
                span=cal(end,1)-cal(1,1);
                reason=sprintf('CALIBRATING: keep still (%.1f / 5 s)',min(span,5));
                if span>=CAL_SECONDS && size(cal,1)>=200
                    stationary=all(std(cal(:,2:4),0,1)<.025) ...
                        &&all(std(cal(:,5:7),0,1)<.5) ...
                        &&norm(mean(cal(:,5:7),1))<5;
                    mag=mean(sqrt(sum(cal(:,2:4).^2,2)));
                    if stationary && mag>.8 && mag<1.2
                        bias=mean(cal(:,5:7),1);gref=mag;
                        q=tiltQuaternion(mean(cal(:,2:4),1));
                        calibrated=true;prevOmega=(w-bias)*pi/180;
                        lastYaw=0;continuousYaw=0;
                        reason='CALIBRATED';
                        fprintf('Calibration %d bias: %.5f %.5f %.5f deg/s\n',calId,bias);
                    else
                        reason='Movement detected: keep sensor still for 5 s';
                    end
                end
            else
                omega=(w-bias)*pi/180;
                R=rotation(q);mag=norm(a);
                if mag>0
                    correction=max(0,1-abs(mag/gref-1)/.15);
                    err=cross(a/mag,R(3,:));
                else,err=[0 0 0];end
                corrected=(prevOmega+omega)/2+correction*err;
                angle=norm(corrected)*delta;
                if angle<1e-10,dq=[cos(angle/2) corrected*delta/2];
                else,dq=[cos(angle/2) corrected/norm(corrected)*sin(angle/2)];end
                q=multiply(q,dq);q=q/norm(q);prevOmega=omega;
            end
            if calibrated
                R=rotation(q);
                roll=atan2(R(3,2),R(3,3));pitch=asin(max(-1,min(1,-R(3,1))));
                yaw=atan2(R(2,1),R(1,1));
                continuousYaw=continuousYaw+atan2(sin(yaw-lastYaw),cos(yaw-lastYaw));lastYaw=yaw;
                rpy=[roll pitch continuousYaw]*180/pi;
                valid=true;qLog=q;wc=w-bias;latest.R=R;
            end
        end
        latest.a=a;latest.w=wc;latest.rpy=rpy;latest.temp=temp;latest.weight=correction;
        displayGyro=wc;if ~calibrated,displayGyro=w;end
        hHead=mod(hHead,size(H,1))+1;H(hHead,:)=[host a displayGyro rpy];hCount=min(hCount+1,size(H,1));
        values=[host v(1:2) calId double(valid) a wc rpy qLog bias temp correction];
        fprintf(poseFile,'%.12g',values(1));fprintf(poseFile,',%.12g',values(2:end));fprintf(poseFile,'\n');
    end

    function render(host)
        stale=host-lastPacketHost>.25;
        text=reason;
        if stale,text='STALE / WAITING: no recent packet';end
        if host-lastStatus>=.2
          lastStatus=host;
          set(status,'String',sprintf('%s\nRX %.1f Hz | UI %.0f FPS | draw %.0f ms | backlog %d B\nBias: %.3f  %.3f  %.3f deg/s', ...
            text,rxHz,displayFps,drawMs,s.NumBytesAvailable,bias));
          if get(fastBox,'Value')
            set(numbers,'String',sprintf(['Roll       %8.2f deg\nPitch     %8.2f deg\nYaw       %8.2f deg\n\n' ...
                'Accel XYZ (g)\n%.3f    %.3f    %.3f\n\nGyro XYZ (deg/s)\n%.2f    %.2f    %.2f\n\n' ...
                'Temperature: %.2f C\n\nRecording every valid packet.'], ...
                latest.rpy,latest.a,latest.w,latest.temp));
          end
        end
        if ~get(fastBox,'Value') && host-lastChart>=1/CHART_FPS
          lastChart=host;
          if hCount>0
            idx=mod((hHead-hCount:hHead-1),size(H,1))+1;D=H(idx,:);
            D=D(D(:,1)>=host-DISPLAY_SECONDS,:);cols={[8 9 10],[2 3 4],[5 6 7]};
            % Only decimate the viewer, never the recording or fusion.
            if size(D,1)>300,D=D(unique(round(linspace(1,size(D,1),300))),:);end
            for j=1:3
                for k=1:3,set(chartLines(j,k),'XData',D(:,1)-host,'YData',D(:,cols{j}(k)));end
                % Expand only when necessary; avoid per-frame auto-limits.
                vals=D(:,cols{j});vals=vals(isfinite(vals));
                if ~isempty(vals)
                    yl=ylim(chartAxes(j));ext=max(abs(vals));
                    if ext>max(abs(yl)),ylim(chartAxes(j),[-1.1*ext 1.1*ext]);end
                end
            end
          end
        end
        visible=calibrated && ~stale;
        if visible
            targetQ=q;
            if isempty(displayQ) || ~get(smoothBox,'Value')
                displayQ=targetQ;
            else
                alpha=1-exp(-max(0,host-displayHost)/DISPLAY_TAU);
                displayQ=slerpDisplay(displayQ,targetQ,alpha);
            end
            displayHost=host;
            R=rotation(displayQ);set(body,'Vertices',vertices*R.','Visible','on');
            for k=1:3,set(basis(k),'XData',[0 R(1,k)],'YData',[0 R(2,k)],'ZData',[0 R(3,k)]);end
        else
            displayQ=[];displayHost=host;
            set(body,'Visible','off');
            for k=1:3,set(basis(k),'XData',NaN,'YData',NaN,'ZData',NaN);end
        end
        pairs=[1 2;1 3;2 3];plane=get(planeMenu,'Value');ij=pairs(plane,:);xyz='XYZ';
        source=get(sourceMenu,'Value');
        if any(previousMode~=[plane source])
            previousMode=[plane source];
            for k=1:3,set(projection(k),'XData',NaN,'YData',NaN);end
            if source==1
                title(ax2,'Body axes projected into world plane');
                xlabel(ax2,['World ' xyz(ij(1))]);ylabel(ax2,['World ' xyz(ij(2))]);
                set(planeLegend,'Visible','on');
            else
                if source==2,unit='g';title(ax2,'Acceleration vector (includes gravity)');
                else,unit='deg/s';title(ax2,'Bias-corrected angular velocity');end
                xlabel(ax2,['Body ' xyz(ij(1)) ' (' unit ')']);ylabel(ax2,['Body ' xyz(ij(2)) ' (' unit ')']);
                set(planeLegend,'Visible','off');
            end
        end
        if source==1
            lim=1.2;
            if visible
                for k=1:3,set(projection(k),'XData',[0 R(ij(1),k)],'YData',[0 R(ij(2),k)]);end
            else
                for k=1:3,set(projection(k),'XData',NaN,'YData',NaN);end
            end
        else
            if source==2,vector=latest.a;lim=2;
            else,vector=latest.w;lim=150;end
            if ~stale && all(isfinite(vector))
                lim=max(lim,1.2*max(abs(vector(ij))));
                set(projection(1),'XData',[0 vector(ij(1))],'YData',[0 vector(ij(2))]);
            else
                set(projection(1),'XData',NaN,'YData',NaN);
            end
        end
        if isempty(lastPlaneLimits)||lim~=lastPlaneLimits
            xlim(ax2,[-lim lim]);ylim(ax2,[-lim lim]);lastPlaneLimits=lim;
        end
    end

    function resetCalibration(message)
        calibrated=false;bias=[NaN NaN NaN];cal=[];prevOmega=[];
        lastYaw=0;continuousYaw=0;calId=calId+1;reason=message;
        displayQ=[];displayHost=NaN;
        latest.rpy=[NaN NaN NaN];latest.w=[NaN NaN NaN];
    end
    function requestCalibration(~,~)
        resetCalibration('Recalibrating: hold sensor still for 5 s');
    end
    function requestStop(~,~),stop=true;end
    function toggleCharts(~,~)
        if get(fastBox,'Value')
            set(chartPanel,'Visible','off');set(numbers,'Visible','on');
        else
            set(numbers,'Visible','off');set(chartPanel,'Visible','on');lastChart=-Inf;
        end
    end
end

function guard=makeFileGuard(ids)
% Separate function scope: never access the live function's shared workspace
% during its destruction. Capture the resource values at registration time.
guard=onCleanup(@()closeFiles(ids));
end
function closeFiles(ids)
for k=1:numel(ids)
    if ids(k)>=0
        try,fclose(ids(k));catch,end
    end
end
end
function guard=makeHandleGuard(object)
guard=onCleanup(@()deleteResource(object));
end
function deleteResource(object)
try
    if isvalid(object),delete(object);end
catch
    % It may already have been deleted by the user or an earlier error.
end
end

function q=slerpDisplay(a,b,alpha)
% Shortest-arc quaternion interpolation; only used by the viewer.
d=dot(a,b);
if d<0,b=-b;d=-d;end
d=max(-1,min(1,d));
if d>.9995
    q=a+alpha*(b-a);
else
    theta=acos(d);
    q=(sin((1-alpha)*theta)*a+sin(alpha*theta)*b)/sin(theta);
end
q=q/norm(q);
end

function q=tiltQuaternion(a)
r=atan2(a(2),a(3));p=atan2(-a(1),hypot(a(2),a(3)));
q=[cos(r/2)*cos(p/2),sin(r/2)*cos(p/2),cos(r/2)*sin(p/2),-sin(r/2)*sin(p/2)];
end
function q=multiply(q,r)
q=[q(1)*r(1)-dot(q(2:4),r(2:4)),q(1)*r(2:4)+r(1)*q(2:4)+cross(q(2:4),r(2:4))];
end
function R=rotation(q)
w=q(1);x=q(2);y=q(3);z=q(4);
R=[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y); ...
   2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x); ...
   2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)];
end
