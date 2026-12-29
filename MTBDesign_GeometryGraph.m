%% Plotting Bike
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
clr.RiderCG = [255 0 200] / 255;       % hot pink
clr.BikeCG = [128 128 128] / 255;      % gray
clr.CG = [0 0 0];                      % black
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
scatter(FxSag,FySag,75,'black','*','LineWidth',1.5,'HandleVisibility','off');
scatter(RxSag,RySag,75,'black','*','LineWidth',1.5,'HandleVisibility','off');

% Wheels + Tires
r = 740 / 2; % mm
wheelAng = linspace(0, 2 * pi, 1000);
FWheel_x = FxSag + r * cos(wheelAng);
FWheel_y = FySag + r * sin(wheelAng);
RWheel_x = RxSag + r * cos(wheelAng);
RWheel_y = RySag + r * sin(wheelAng);
plot(FWheel_x,FWheel_y,'black','LineWidth',1.5,'HandleVisibility','off');
plot(RWheel_x,RWheel_y,'black','LineWidth',1.5,'HandleVisibility','off');

% Seat Tube
scatter(seatTubeSagx,seatTubeSagy,50,clr.SeatTubeTop,'filled','o','DisplayName','Seat Tube Top');
BBToSeatTubex = [0,seatTubeSagx];
BBToSeatTubey = [0,seatTubeSagy];
plot(BBToSeatTubex,BBToSeatTubey,'Color',clr.SeatTube,'LineWidth',1.5,'DisplayName','Seat Tube');

% Saddle
scatter(saddleSagx,saddleSagy,50,clr.Saddle,'filled','o','DisplayName','Saddle');
seatTubeToSaddlex = [seatTubeSagx,saddleSagx];
seatTubeToSaddley = [seatTubeSagy,saddleSagy];
plot(seatTubeToSaddlex,seatTubeToSaddley,'black','LineWidth',1.5,'HandleVisibility','off');

% Head Tube
scatter(headTubeTopSagx,headTubeTopSagy,50,clr.HeadTubeTop,'filled','o','DisplayName','Head Tube Top');
scatter(headTubeBotSagx,headTubeBotSagy,50,clr.HeadTubeBot,'filled','o','DisplayName','Head Tube Bottom');
headTubex = [headTubeTopSagx,headTubeBotSagx];
headTubey = [headTubeTopSagy,headTubeBotSagy];
plot(headTubex,headTubey,'Color',clr.HeadTube,'LineWidth',1.5,'DisplayName','Head Tube');

% Down Tube
downTubex = [0,headTubeBotSagx];
downTubey = [0,headTubeBotSagy];
plot(downTubex,downTubey,'Color',clr.DownTube,'LineWidth',1.5,'DisplayName','Down Tube');

% Top Tube
topTubex = [headTubeTopSagx,topTubeAttachmentSagx];
topTubey = [headTubeTopSagy,topTubeAttachmentSagy];
plot(topTubex,topTubey,'Color',clr.TopTube,'LineWidth',1.5,'DisplayName','Top Tube');

% Fork
forkx = [headTubeBotSagx, crownSagx, forkEndSagx, FxSag]; % last step = fork offset to the axle
forky = [headTubeBotSagy, crownSagy, forkEndSagy, FySag];
plot(forkx, forky, 'black', 'LineWidth', 1.5, 'HandleVisibility', 'off');

% Handlebar
scatter(stemClampSagx,stemClampSagy,50,clr.StemClamp,'filled','o','DisplayName','Stem Clamp');
scatter(handleSagx,handleSagy,50,clr.Handlebar,'filled','o','DisplayName','Handlebar Center Point');
handlebarx = [stemClampSagx,handleSagx];
handlebary = [stemClampSagy,handleSagy];
plot(handlebarx,handlebary,'Color',clr.Stem,'LineWidth',1.5,'DisplayName','Stem');
steererx = [headTubeTopSagx,stemClampSagx];
steerery = [headTubeTopSagy,stemClampSagy];
plot(steererx,steerery,'Color',clr.Steerer,'LineWidth',1.5,'DisplayName','Steerer');


%% Plotting Rider
% CGs
riderCGSag = rot * rider.CG(:);
bikeCGSag = rot * bike.CG(:);
CGSag = rot * CG(:);
scatter(riderCGSag(1),riderCGSag(2),75,clr.RiderCG,'x','LineWidth',1.5,'DisplayName','Rider CG');
scatter(bikeCGSag(1),bikeCGSag(2),75,clr.BikeCG,'x','LineWidth',1.5,'DisplayName','Bike CG');
scatter(CGSag(1),CGSag(2),200,clr.CG,'filled','p','DisplayName','Overall CG');

% Joint A
jointANames = string(fieldnames(rider.cg.jointA));
for i = 1:length(jointANames)
    jointName = jointANames(i);
    joint = rot * rider.cg.jointA.(jointName)(:);
    scatter(joint(1),joint(2),10,'k','filled','o','HandleVisibility','off');
end

% Joint B
jointBNames = string(fieldnames(rider.cg.jointB));
for i = 1:length(jointBNames)
    jointName = jointBNames(i);
    joint = rot * rider.cg.jointB.(jointName)(:);
    scatter(joint(1),joint(2),10,'k','filled','o','HandleVisibility','off');
end

% Segments
segmentNames = string(fieldnames(rider.cg.loc));
for i = 1:length(segmentNames)
    segmentName = segmentNames(i);
    if segmentName == "HeadNeck"
        continue;
    else
        rA = rot * rider.cg.jointA.(jointA(i))(:);
        rB = rot * rider.cg.jointB.(jointB(i))(:);
        segmentStart = [rA(1),rB(1)];
        segmentEnd = [rA(2),rB(2)];
        plot(segmentStart,segmentEnd,'k','LineWidth',1,'HandleVisibility','off');
    end
end


%% Plotting Rear Suspension Geometry
% Instant Center (IC)
scatter(IC(1),IC(2),200,clr.BB,'+','LineWidth',2,'DisplayName','IC');

% Chainstay
scatter(SSRA(1),SSRA(2),50,clr.HorstPivot,'o','filled','LineWidth',2,'DisplayName','Horst Pivot');
scatter(CSBB(1),CSBB(2),50,clr.MainPivot,'o','filled','LineWidth',2,'DisplayName','Main Pivot');
CSx = [SSRA(1),CSBB(1)];
CSy = [SSRA(2),CSBB(2)];
plot(CSx,CSy,'Color',clr.Chainstay,'LineWidth',1.5,'DisplayName','Chainstay');

% Rocker
scatter(RSTChosen(1),RSTChosen(2),50,clr.RockerPivot,'o','filled','LineWidth',2,'DisplayName','Rocker Pivot');
scatter(SSRChosen(1),SSRChosen(2),50,clr.SSRPivot,'o','filled','LineWidth',2,'DisplayName','Seatstay - Rocker Pivot');
scatter(RSChosen(1),RSChosen(2),50,clr.RSPivot,'o','filled','LineWidth',2,'DisplayName','Shock - Rocker Pivot');
Lr1x = [RSTChosen(1),SSRChosen(1)];
Lr1y = [RSTChosen(2),SSRChosen(2)];
Lr2x = [RSTChosen(1),RSChosen(1)];
Lr2y = [RSTChosen(2),RSChosen(2)];
Lr3x = [SSRChosen(1),RSChosen(1)];
Lr3y = [SSRChosen(2),RSChosen(2)];
plot(Lr1x,Lr1y,'Color',clr.Rocker,'LineWidth',1.5,'HandleVisibility','off');
plot(Lr2x,Lr2y,'Color',clr.Rocker,'LineWidth',1.5,'HandleVisibility','off');
plot(Lr3x,Lr3y,'Color',clr.Rocker,'LineWidth',1.5,'HandleVisibility','off');

% Shock
scatter(SBBChosen(1),SBBChosen(2),50,clr.SBBPivot,'o','filled','LineWidth',2,'DisplayName','Shock - BB Pivot');
shockx = [RSChosen(1),SBBChosen(1)];
shocky = [RSChosen(2),SBBChosen(2)];
plot(shockx,shocky,'Color',clr.Shock,'LineWidth',1.5,'DisplayName','Shock');

% Seatstay
SSRA = RPosRot;
scatter(SSRA(1),SSRA(2),50,clr.AxlePivot,'o','filled','LineWidth',2,'DisplayName','Seatstay - Rear Axle Pivot');
SSx = [SSRA(1),SSRChosen(1)];
SSy = [SSRA(2),SSRChosen(2)];
plot(SSx,SSy,'Color',clr.Seatstay,'LineWidth',1.5,'DisplayName','Seatstay');


%% Finishing Touches to Figure
title("Geometry Graph of MTB at Sag");
xlabel("X");
ylabel("Y");
hold off;
legend('Location', 'northeastoutside');
axis equal;