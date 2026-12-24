%% Plotting Bike
figure();

% Bottom Bracket
scatter(0,0,50,'red','filled','o','DisplayName','Bottom Bracket');
hold on;
grid on;

% Axle
scatter(Fx0,Fy0,50,'black','filled','o','HandleVisibility','off');
scatter(Rx0,Ry0,50,'black','filled','o','HandleVisibility','off');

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
scatter(seatTubex,seatTubey,50,'filled','o','DisplayName','Seat Tube Top');
BBToSeatTubex = [0,seatTubex];
BBToSeatTubey = [0,seatTubey];
plot(BBToSeatTubex,BBToSeatTubey,'LineWidth',1.5,'DisplayName','Seat Tube');

% Saddle
scatter(saddlex,saddley,50,'filled','o','DisplayName','Saddle');
seatTubeToSaddlex = [seatTubex,saddlex];
seatTubeToSaddley = [seatTubey,saddley];
plot(seatTubeToSaddlex,seatTubeToSaddley,'black','LineWidth',1.5,'HandleVisibility','off');

% Head Tube
scatter(headTubeTopx,headTubeTopy,50,'filled','o','DisplayName','Head Tube Top');
scatter(headTubeBotx,headTubeBoty,50,'filled','o','DisplayName','Head Tube Bottom');
headTubex = [headTubeTopx,headTubeBotx];
headTubey = [headTubeTopy,headTubeBoty];
plot(headTubex,headTubey,'LineWidth',1.5,'DisplayName','Head Tube');

% Down Tube
downTubex = [0,headTubeBotx];
downTubey = [0,headTubeBoty];
plot(downTubex,downTubey,'LineWidth',1.5,'DisplayName','Down Tube');

% Top Tube
topTubex = [headTubeTopx,topTubeAttachmentx];
topTubey = [headTubeTopy,topTubeAttachmenty];
plot(topTubex,topTubey,'LineWidth',1.5,'DisplayName','Top Tube');

% Fork
forkx = [headTubeBotx, crownx, forkEndx, Fx0]; % last step = fork offset to the axle
forky = [headTubeBoty, crowny, forkEndy, Fy0];
plot(forkx, forky, 'black', 'LineWidth', 1.5, 'HandleVisibility', 'off');

% Handlebar
scatter(stemClampx,stemClampy,50,'filled','o','DisplayName','Stem Clamp');
scatter(handlex,handley,50,'filled','o','DisplayName','Handlebar Center Point');
handlebarx = [stemClampx,handlex];
handlebary = [stemClampy,handley];
plot(handlebarx,handlebary,'LineWidth',1.5,'DisplayName','Stem');
steererx = [headTubeTopx,stemClampx];
steerery = [headTubeTopy,stemClampy];
plot(steererx,steerery,'LineWidth',1.5,'DisplayName','Steerer');


%% Plotting Rider
% CGs
scatter(rider.CG(1),rider.CG(2),50,'filled','o','DisplayName','Rider CG');
scatter(bike.CG(1),bike.CG(2),50,'filled','o','DisplayName','Bike CG');
scatter(CG(1),CG(2),50,'filled','o','DisplayName','Overall CG');

legend('Location', 'northeastoutside');
axis equal;