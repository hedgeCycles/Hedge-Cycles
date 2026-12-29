%% Rear Suspension at Top-Out (Unsagged)
% Solve the chosen linkage at full shock extension, in the sag frame
rot2D = @(t) [cos(t) -sin(t); sin(t) cos(t)];
RSTs = RSTChosen(:)'; % rocker - seat tube pivot (frame-fixed)
SSRs = SSRChosen(:)'; % seat stay - rocker pivot at sag
RSs = RSChosen(:)'; % rocker - shock pivot at sag
SBBs = SBBChosen(:)'; % shock - frame pivot (frame-fixed)
CSBBs = CSBB(:)'; % main pivot (frame-fixed)
CSSSs = CSSSsag(:)'; % Horst pivot at sag
As = RPosRot(:)'; % rear axle at sag

% Fixed link lengths and sag angles
Lrs = norm(RSs - RSTs);
Lcs = norm(CSSSs - CSBBs);
Lss = norm(SSRs - CSSSs);
psi0 = atan2(RSs(2) - RSTs(2), RSs(1) - RSTs(1));
phi0 = atan2(SSRs(2) - CSSSs(2), SSRs(1) - CSSSs(1));
axleOffset = As - CSSSs;

% Shock eye at full extension
[P1,P2] = circleIntersect(RSTs,Lrs,SBBs,Ls);
if norm(P1 - RSs) < norm(P2 - RSs), RSTop = P1; else, RSTop = P2; end

% Rocker rotation and seat stay - rocker pivot
psiTop = atan2(RSTop(2) - RSTs(2), RSTop(1) - RSTs(1)) - psi0;
SSRTop = RSTs + (rot2D(psiTop) * (SSRs - RSTs)')';

% Horst pivot
[P1,P2] = circleIntersect(CSBBs,Lcs,SSRTop,Lss);
if norm(P1 - CSSSs) < norm(P2 - CSSSs), CSSSTop = P1; else, CSSSTop = P2; end

% Rear axle
phiTop = atan2(SSRTop(2) - CSSSTop(2), SSRTop(1) - CSSSTop(1)) - phi0;
ATop = CSSSTop + (rot2D(phiTop) * axleOffset')';

fprintf("\nTop-out rear axle from linkage: (%.1f, %.1f) mm\n", AFrame);
fprintf("Top-out rear axle from FrameGeometry (RPos): (%.1f, %.1f) mm\n", RPos);


%% Plotting Bike as Built
figure();

% Colors (points and lines use separate sets -- a dot and a line never get confused in the legend)
% Points
clr.BB = [228 26 28] / 255;            % red
clr.SeatTubeTop = [255 127 0] / 255;   % orange
clr.Saddle = [77 175 74] / 255;        % green
clr.HeadTubeTop = [55 126 184] / 255;  % blue
clr.HeadTubeBot = [0 200 220] / 255;   % cyan
clr.StemClamp = [152 78 163] / 255;    % purple
clr.Handlebar = [166 86 40] / 255;     % brown
clr.HorstPivot = [0 128 128] / 255;    % teal
clr.MainPivot = [0 0 128] / 255;       % navy
clr.RockerPivot = [230 171 2] / 255;   % gold
clr.SSRPivot = [128 0 0] / 255;        % maroon
clr.RSPivot = [128 128 0] / 255;       % olive
clr.SBBPivot = [247 129 191] / 255;    % light pink
clr.AxlePivot = [210 180 140] / 255;   % tan
% Lines
clr.SeatTube = [55 126 184] / 255;     % blue
clr.HeadTube = [228 26 28] / 255;      % red
clr.DownTube = [77 175 74] / 255;      % green
clr.TopTube = [255 127 0] / 255;       % orange
clr.Stem = [152 78 163] / 255;         % purple
clr.Steerer = [166 86 40] / 255;       % brown
clr.Chainstay = [0 128 128] / 255;     % teal
clr.Seatstay = [128 0 0] / 255;        % maroon
clr.Shock = [247 129 191] / 255;       % light pink
clr.Rocker = [230 171 2] / 255;        % gold

% Bottom Bracket
scatter(0,0,100,clr.BB,'filled','o','DisplayName','Bottom Bracket');
hold on;
grid on;

% Axle
scatter(FPos(1),FPos(2),75,'black','*','LineWidth',1.5,'HandleVisibility','off');
scatter(AFrame(1),AFrame(2),75,'black','*','LineWidth',1.5,'HandleVisibility','off');

% Wheels + Tires
r = 740 / 2; % mm
wheelAng = linspace(0, 2 * pi, 1000);
FWheel_x = FPos(1) + r * cos(wheelAng);
FWheel_y = FPos(2) + r * sin(wheelAng);
RWheel_x = AFrame(1) + r * cos(wheelAng);
RWheel_y = AFrame(2) + r * sin(wheelAng);
plot(FWheel_x,FWheel_y,'black','LineWidth',1.5,'HandleVisibility','off');
plot(RWheel_x,RWheel_y,'black','LineWidth',1.5,'HandleVisibility','off');

% Seat Tube
scatter(seatTubex,seatTubey,50,clr.SeatTubeTop,'filled','o','DisplayName','Seat Tube Top');
BBToSeatTubex = [0,seatTubex];
BBToSeatTubey = [0,seatTubey];
plot(BBToSeatTubex,BBToSeatTubey,'Color',clr.SeatTube,'LineWidth',1.5,'DisplayName','Seat Tube');

% Saddle
scatter(saddlex,saddley,50,clr.Saddle,'filled','o','DisplayName','Saddle');
seatTubeToSaddlex = [seatTubex,saddlex];
seatTubeToSaddley = [seatTubey,saddley];
plot(seatTubeToSaddlex,seatTubeToSaddley,'black','LineWidth',1.5,'HandleVisibility','off');

% Head Tube
scatter(headTubeTopx,headTubeTopy,50,clr.HeadTubeTop,'filled','o','DisplayName','Head Tube Top');
scatter(headTubeBotx,headTubeBoty,50,clr.HeadTubeBot,'filled','o','DisplayName','Head Tube Bottom');
headTubex = [headTubeTopx,headTubeBotx];
headTubey = [headTubeTopy,headTubeBoty];
plot(headTubex,headTubey,'Color',clr.HeadTube,'LineWidth',1.5,'DisplayName','Head Tube');

% Down Tube
downTubex = [0,headTubeBotx];
downTubey = [0,headTubeBoty];
plot(downTubex,downTubey,'Color',clr.DownTube,'LineWidth',1.5,'DisplayName','Down Tube');

% Top Tube
topTubex = [headTubeTopx,topTubeAttachmentx];
topTubey = [headTubeTopy,topTubeAttachmenty];
plot(topTubex,topTubey,'Color',clr.TopTube,'LineWidth',1.5,'DisplayName','Top Tube');

% Fork
forkx = [headTubeBotx, crownx, forkEndx, FPos(1)]; % last step = fork offset to the axle
forky = [headTubeBoty, crowny, forkEndy, FPos(2)];
plot(forkx, forky, 'black', 'LineWidth', 1.5, 'HandleVisibility', 'off');

% Handlebar
scatter(stemClampx,stemClampy,50,clr.StemClamp,'filled','o','DisplayName','Stem Clamp');
scatter(handlex,handley,50,clr.Handlebar,'filled','o','DisplayName','Handlebar Center Point');
handlebarx = [stemClampx,handlex];
handlebary = [stemClampy,handley];
plot(handlebarx,handlebary,'Color',clr.Stem,'LineWidth',1.5,'DisplayName','Stem');
steererx = [headTubeTopx,stemClampx];
steerery = [headTubeTopy,stemClampy];
plot(steererx,steerery,'Color',clr.Steerer,'LineWidth',1.5,'DisplayName','Steerer');


%% Plotting Rear Suspension at Top-Out
% Chainstay
scatter(CSSSFrame(1),CSSSFrame(2),50,clr.HorstPivot,'o','filled','LineWidth',2,'DisplayName','Horst Pivot');
scatter(CSBBFrame(1),CSBBFrame(2),50,clr.MainPivot,'o','filled','LineWidth',2,'DisplayName','Main Pivot');
CSx = [CSSSFrame(1),CSBBFrame(1)];
CSy = [CSSSFrame(2),CSBBFrame(2)];
plot(CSx,CSy,'Color',clr.Chainstay,'LineWidth',1.5,'DisplayName','Chainstay');

% Rocker
scatter(RSTFrame(1),RSTFrame(2),50,clr.RockerPivot,'o','filled','LineWidth',2,'DisplayName','Rocker Pivot');
scatter(SSRFrame(1),SSRFrame(2),50,clr.SSRPivot,'o','filled','LineWidth',2,'DisplayName','Seatstay - Rocker Pivot');
scatter(RSFrame(1),RSFrame(2),50,clr.RSPivot,'o','filled','LineWidth',2,'DisplayName','Shock - Rocker Pivot');
Lr1x = [RSTFrame(1),SSRFrame(1)];
Lr1y = [RSTFrame(2),SSRFrame(2)];
Lr2x = [RSTFrame(1),RSFrame(1)];
Lr2y = [RSTFrame(2),RSFrame(2)];
Lr3x = [SSRFrame(1),RSFrame(1)];
Lr3y = [SSRFrame(2),RSFrame(2)];
plot(Lr1x,Lr1y,'Color',clr.Rocker,'LineWidth',1.5,'HandleVisibility','off');
plot(Lr2x,Lr2y,'Color',clr.Rocker,'LineWidth',1.5,'HandleVisibility','off');
plot(Lr3x,Lr3y,'Color',clr.Rocker,'LineWidth',1.5,'HandleVisibility','off');

% Shock
scatter(SBBFrame(1),SBBFrame(2),50,clr.SBBPivot,'o','filled','LineWidth',2,'DisplayName','Shock - BB Pivot');
shockx = [RSFrame(1),SBBFrame(1)];
shocky = [RSFrame(2),SBBFrame(2)];
plot(shockx,shocky,'Color',clr.Shock,'LineWidth',1.5,'DisplayName','Shock');

% Seatstay
scatter(AFrame(1),AFrame(2),50,clr.AxlePivot,'o','filled','LineWidth',2,'DisplayName','Seatstay - Rear Axle Pivot');
SSx = [AFrame(1),SSRFrame(1)];
SSy = [AFrame(2),SSRFrame(2)];
plot(SSx,SSy,'Color',clr.Seatstay,'LineWidth',1.5,'DisplayName','Seatstay');


%% Finishing Touches to Figure
title("Geometry Graph of MTB as Built (Top-Out)");
xlabel("X");
ylabel("Y");
hold off;
legend('Location', 'northeastoutside');
axis equal;


%% Local Functions
function [P1,P2] = circleIntersect(C1,r1,C2,r2)
v = C2 - C1;
d = norm(v);
if d > r1 + r2 || d < abs(r1 - r2)
    P1 = [NaN NaN]; P2 = [NaN NaN];
    return;
end
a = (r1^2 - r2^2 + d^2) / (2 * d);
h = sqrt(r1^2 - a^2);
P0 = C1 + a * v / d;
nrm = [-v(2), v(1)] / d;
P1 = P0 + h * nrm;
P2 = P0 - h * nrm;
end
