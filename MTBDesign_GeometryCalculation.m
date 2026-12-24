%% Geometry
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


%% Bike Points
% Axle
Fx0 = FPos(1);
Fy0 = FPos(2);
Rx0 = RPos(1);
Ry0 = RPos(2);

% Seat Tube
seatTubex = STtop(1);
seatTubey = STtop(2);

% Saddle
seatTubeAng = atan(seatTubex / seatTubey);
saddlex = Hsaddle * sin(seatTubeAng);
saddley = Hsaddle * cos(seatTubeAng);

% Head Tube
headTubeTopx = Htop(1);
headTubeTopy = Htop(2);
headTubeBotx = Hbot(1);
headTubeBoty = Hbot(2);

% Top Tube
topTubeOffset = 70; % mm
topTubeOffsetx = topTubeOffset * sin(seatTubeAng);
topTubeOffsety = topTubeOffset * cos(seatTubeAng);
topTubeAttachmentx = seatTubex - topTubeOffsetx;
topTubeAttachmenty = seatTubey - topTubeOffsety;

% Fork
crownx = headTubeBotx + sL * cosd(theta);     % bottom of crown, down the steer axis
crowny = headTubeBoty - sL * sind(theta);
forkEndx = crownx + A2C * cosd(theta);         % end of fork leg, still on the steer axis
forkEndy = crowny - A2C * sind(theta);

% Handlebar
headTubeAng = atan2d(headTubeTopy - headTubeBoty, headTubeBotx - headTubeTopx);
steerUp = hsCap + spacers + stemH / 2;
stemClampx = headTubeTopx - steerUp * cosd(headTubeAng);
stemClampy = headTubeTopy + steerUp * sind(headTubeAng);
stemDir = 90 - headTubeAng + stemAng;
handlex = stemClampx + stemL * cosd(stemDir);
handley = stemClampy + stemL * sind(stemDir);

% Grip
gripx = handlex - (barWidth / 2 - 100) * sind(barSweep);
gripy = handley + barRise;