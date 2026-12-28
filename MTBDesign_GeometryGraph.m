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
% Lines
clr.SeatTube = [55 126 184] / 255;     % blue
clr.HeadTube = [228 26 28] / 255;      % red
clr.DownTube = [77 175 74] / 255;      % green
clr.TopTube = [255 127 0] / 255;       % orange
clr.Stem = [152 78 163] / 255;         % purple
clr.Steerer = [166 86 40] / 255;       % brown

% Bottom Bracket
scatter(0,0,100,clr.BB,'filled','o','DisplayName','Bottom Bracket');
hold on;
grid on;

% Axle
scatter(Fx0,Fy0,75,'black','*','LineWidth',1.5,'HandleVisibility','off');
scatter(Rx0,Ry0,75,'black','*','LineWidth',1.5,'HandleVisibility','off');

% Wheels + Tires
r = 740 / 2; % mm
wheelAng = linspace(0, 2 * pi, 1000);
FWheel_x = Fx0 + r * cos(wheelAng);
FWheel_y = Fy0 + r * sin(wheelAng);
RWheel_x = Rx0 + r * cos(wheelAng);
RWheel_y = Ry0 + r * sin(wheelAng);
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
forkx = [headTubeBotx, crownx, forkEndx, Fx0]; % last step = fork offset to the axle
forky = [headTubeBoty, crowny, forkEndy, Fy0];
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


%% Plotting Rider
% CGs
scatter(rider.CG(1),rider.CG(2),75,clr.RiderCG,'x','LineWidth',1.5,'DisplayName','Rider CG');
scatter(bike.CG(1),bike.CG(2),75,clr.BikeCG,'x','LineWidth',1.5,'DisplayName','Bike CG');
scatter(CG(1),CG(2),200,clr.CG,'filled','p','DisplayName','Overall CG');

% Joint A
jointANames = string(fieldnames(rider.cg.jointA));
for i = 1:length(jointANames)
    jointName = jointANames(i);
    joint = rider.cg.jointA.(jointName);
    scatter(joint(1),joint(2),10,'k','filled','o','HandleVisibility','off');
end

% Joint B
jointBNames = string(fieldnames(rider.cg.jointB));
for i = 1:length(jointBNames)
    jointName = jointBNames(i);
    joint = rider.cg.jointB.(jointName);
    scatter(joint(1),joint(2),10,'k','filled','o','HandleVisibility','off');
end

% Segments
segmentNames = string(fieldnames(rider.cg.loc));
for i = 1:length(segmentNames)
    segmentName = segmentNames(i);
    if segmentName == "HeadNeck"
        continue;
    else
        rA = rider.cg.jointA.(jointA(i));
        rB = rider.cg.jointB.(jointB(i));
        segmentStart = [rA(1),rB(1)];
        segmentEnd = [rA(2),rB(2)];
        plot(segmentStart,segmentEnd,'k','LineWidth',1,'HandleVisibility','off');
    end
end


%% Plotting Rear Suspension Geometry
% Instant Center (IC)
scatter(IC(1),IC(2),200,clr.BB,'+','LineWidth',2,'DisplayName','IC');

% Chainstay
scatter(SSRA(1),SSRA(2),50,'green','o','filled','LineWidth',2,'DisplayName','Horst Pivot');
scatter(CSBB(1),CSBB(2),50,'green','o','filled','LineWidth',2,'DisplayName','Main Pivot');
CSx = [SSRA(1),CSBB(1)];
CSy = [SSRA(2),CSBB(2)];
plot(CSx,CSy,'Color','green','LineWidth',1.5,'DisplayName','Chainstay');


%% Finishing Touches to Figure
title("Geometry Graph of MTB at Squat");
xlabel("X");
ylabel("Y");
hold off;
legend('Location', 'northeastoutside');
axis equal;