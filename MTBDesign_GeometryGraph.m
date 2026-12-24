%% Geometry
% Run Frame Geometry Calcs
run('MTBDesign_FrameGeometry.m');

% Get Frame Geometry Results
geom = struct( ...
    'theta', theta, 'thetaSag', thetaSag, ... % head angle [deg]
    'w', w, 'wSag', wSag, ...                 % wheelbase [mm]
    'hBB', hBB, 'hBBSag', hBBSag, ...         % BB height [mm]
    'Htop', Htop, 'Hbot', Hbot, ...           % Heat Tube [mm]
    'stack', S, 'reach', Re, ...              % [mm]
    'trailMech', tm, 'trailGround', c, ...    % [mm]
    'RPos', RPos, 'FPos', FPos, ...           % axle positions, BB origin [mm]
    'A2C', A2C);                              % Axle-to-crown distance [mm]

% Rider Fit (from the rider fit calculator)
fitStature = 1727; % rider stature [mm]
fitInseam = 762; % rider inseam [mm]
Lcrank = 165; % crank length [mm]
Hsaddle = 659; % saddle height, BB to saddle top along seatpost [mm]
ESTAsag = 77.0; % effective seat tube angle at sag [deg]
ESTA = 77.7; % effective seat tube angle, unsagged [deg]
saddlePos = [-140; 644]; % saddle top from BB, unsagged [mm]
alphaST = 74.0; % actual seat tube angle [deg]
offST = 43; % seat tube axis offset ahead of BB [mm]
Lst = 383; % seat tube length [mm]
STtop = [-65; 380]; % top of seat tube [mm]
stemL = 45; stemAng = 0; spacers = 15; % cockpit [mm, deg]
barRise = 25; barWidth = 780; barSweep = 9; % [mm, mm, deg]
gripPos = [446; 727]; % grip from BB [mm]
hipPos = [-140; 699]; shoulderPos = [-10; 1214]; % rider joints [mm]

% Cockpit inputs
hsCap = 10;      % headset top cap [mm]
stemH = 40;      % stem clamp height [mm]


%% Plotting
figure();

% Bottom Bracket
scatter(0,0,50,'red','filled','o','DisplayName','Bottom Bracket');
hold on;
grid on;

% Axle
Fx0 = FPos(1);
Fy0 = FPos(2);
Rx0 = RPos(1);
Ry0 = RPos(2);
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
seatTubex = STtop(1);
seatTubey = STtop(2);
scatter(seatTubex,seatTubey,50,'filled','o','DisplayName','Seat Tube Top');
BBToSeatTubex = [0,seatTubex];
BBToSeatTubey = [0,seatTubey];
plot(BBToSeatTubex,BBToSeatTubey,'LineWidth',1.5,'DisplayName','Seat Tube');

% Saddle
seatTubeAng = atan(seatTubex / seatTubey);
saddlex = Hsaddle * sin(seatTubeAng);
saddley = Hsaddle * cos(seatTubeAng);
scatter(saddlex,saddley,50,'filled','o','DisplayName','Saddle');
seatTubeToSaddlex = [seatTubex,saddlex];
seatTubeToSaddley = [seatTubey,saddley];
plot(seatTubeToSaddlex,seatTubeToSaddley,'black','LineWidth',1.5,'HandleVisibility','off');

% Head Tube
headTubeTopx = Htop(1);
headTubeTopy = Htop(2);
scatter(headTubeTopx,headTubeTopy,50,'filled','o','DisplayName','Head Tube Top');
headTubeBotx = Hbot(1);
headTubeBoty = Hbot(2);
scatter(headTubeBotx,headTubeBoty,50,'filled','o','DisplayName','Head Tube Bottom');
headTubex = [headTubeTopx,headTubeBotx];
headTubey = [headTubeTopy,headTubeBoty];
plot(headTubex,headTubey,'LineWidth',1.5,'DisplayName','Head Tube');

% Down Tube
downTubex = [0,headTubeBotx];
downTubey = [0,headTubeBoty];
plot(downTubex,downTubey,'LineWidth',1.5,'DisplayName','Down Tube');

% Top Tube
topTubeOffset = 70; % mm
topTubeOffsetx = topTubeOffset * sin(seatTubeAng);
topTubeOffsety = topTubeOffset * cos(seatTubeAng);
topTubeAttachmentx = seatTubex - topTubeOffsetx;
topTubeAttachmenty = seatTubey - topTubeOffsety;
topTubex = [headTubeTopx,topTubeAttachmentx];
topTubey = [headTubeTopy,topTubeAttachmenty];
plot(topTubex,topTubey,'LineWidth',1.5,'DisplayName','Top Tube');

% Fork
crownx = headTubeBotx + sL * cosd(theta);     % bottom of crown, down the steer axis
crowny = headTubeBoty - sL * sind(theta);
forkEndx = crownx + A2C * cosd(theta);         % end of fork leg, still on the steer axis
forkEndy = crowny - A2C * sind(theta);
forkx = [headTubeBotx, crownx, forkEndx, Fx0]; % last step = fork offset to the axle
forky = [headTubeBoty, crowny, forkEndy, Fy0];
plot(forkx, forky, 'black', 'LineWidth', 1.5, 'HandleVisibility', 'off');

% Handlebar
headAng = atan2d(headTubeTopy - headTubeBoty, headTubeBotx - headTubeTopx);
steerUp = hsCap + spacers + stemH / 2;                  
stemClampx = headTubeTopx - steerUp * cosd(headAng);
stemClampy = headTubeTopy + steerUp * sind(headAng);
scatter(stemClampx,stemClampy,50,'filled','o','DisplayName','Stem Clamp');
stemDir = 90 - headAng + stemAng;
handlex = stemClampx + stemL * cosd(stemDir);
handley = stemClampy + stemL * sind(stemDir);
scatter(handlex,handley,50,'filled','o','DisplayName','Handlebar Center Point');
handlebarx = [stemClampx,handlex];
handlebary = [stemClampy,handley];
plot(handlebarx,handlebary,'LineWidth',1.5,'DisplayName','Stem');
steererx = [headTubeTopx,stemClampx];
steerery = [headTubeTopy,stemClampy];
plot(steererx,steerery,'LineWidth',1.5,'DisplayName','Steerer');

% Grip
gripx = handlex - (barWidth / 2 - 100) * sind(barSweep);
gripy = handley + barRise;

legend('Location', 'northeastoutside');
axis equal;

