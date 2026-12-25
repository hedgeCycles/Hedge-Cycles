%% Geometry
% Rider Fit (from rider fit calculator based on ANSUR II)
fitStature = 1727; % rider stature [mm]
fitInseam = 829; % rider inseam [mm]
Lcrank = 165; % crank length [mm]
Hsaddle = 0.883 * fitInseam; % saddle height, BB to saddle top along seatpost [mm]
ESTAsag = 77.0; % effective seat tube angle at sag [deg]
ESTA = 77.7; % effective seat tube angle, unsagged [deg]
saddlePos = [-140; 644]; % saddle top from BB, unsagged [mm]
alphaST = 74.0; % actual seat tube angle [deg]
offST = 43; % seat tube axis offset ahead of BB [mm]
Lst = 383; % seat tube length [mm]
STtop = Lst * [-cosd(ESTA); sind(ESTA)]; % top of seat tube [mm]
stemL = 45; stemAng = 0; spacers = 15; % cockpit [mm, deg]
barRise = 25; barWidth = 780; barSweep = 9; % [mm, mm, deg]
gripPos = [446; 727]; % grip from BB [mm]
hipPos = [-140; 699]; shoulderPos = [-10; 1214]; % rider joints [mm]

% Cockpit inputs
hsCap = 10;      % headset top cap [mm]
stemH = 40;      % stem clamp height [mm]


%% Geometric Calculations
% Axle
Fx0 = FPos(1);
Fy0 = FPos(2);
Rx0 = RPos(1);
Ry0 = RPos(2);

% Wheels + Tires
r = 740 / 2; % mm
wheelAng = linspace(0, 2 * pi, 1000);
FWheel_x = Fx0 + r * cos(wheelAng);
FWheel_y = Fy0 + r * sin(wheelAng);
RWheel_x = Rx0 + r * cos(wheelAng);
RWheel_y = Ry0 + r * sin(wheelAng);

% Seat Tube
seatTubex = STtop(1);
seatTubey = STtop(2);
BBToSeatTubex = [0,seatTubex];
BBToSeatTubey = [0,seatTubey];

% Saddle
seatTubeAng = atan(seatTubex / seatTubey);
saddlex = Hsaddle * sin(seatTubeAng);
saddley = Hsaddle * cos(seatTubeAng);
seatTubeToSaddlex = [seatTubex,saddlex];
seatTubeToSaddley = [seatTubey,saddley];

% Head Tube
headTubeTopx = Htop(1);
headTubeTopy = Htop(2);
headTubeBotx = Hbot(1);
headTubeBoty = Hbot(2);
headTubex = [headTubeTopx,headTubeBotx];
headTubey = [headTubeTopy,headTubeBoty];

% Down Tube
downTubex = [0,headTubeBotx];
downTubey = [0,headTubeBoty];

% Top Tube
topTubeOffset = 70; % mm
topTubeOffsetx = topTubeOffset * sin(seatTubeAng);
topTubeOffsety = topTubeOffset * cos(seatTubeAng);
topTubeAttachmentx = seatTubex - topTubeOffsetx;
topTubeAttachmenty = seatTubey - topTubeOffsety;
topTubex = [headTubeTopx,topTubeAttachmentx];
topTubey = [headTubeTopy,topTubeAttachmenty];

% Fork
crownx = headTubeBotx + sL * cosd(theta);     % bottom of crown, down the steer axis
crowny = headTubeBoty - sL * sind(theta);
forkEndx = crownx + A2C * cosd(theta);         % end of fork leg, still on the steer axis
forkEndy = crowny - A2C * sind(theta);
forkx = [headTubeBotx, crownx, forkEndx, Fx0]; % last step = fork offset to the axle
forky = [headTubeBoty, crowny, forkEndy, Fy0];

% Handlebar
headAng = atan2d(headTubeTopy - headTubeBoty, headTubeBotx - headTubeTopx);
steerUp = hsCap + spacers + stemH / 2;                  
stemClampx = headTubeTopx - steerUp * cosd(headAng);
stemClampy = headTubeTopy + steerUp * sind(headAng);
stemDir = 90 - headAng + stemAng;
handlex = stemClampx + stemL * cosd(stemDir);
handley = stemClampy + stemL * sind(stemDir);
handlebarx = [stemClampx,handlex];
handlebary = [stemClampy,handley];
steererx = [headTubeTopx,stemClampx];
steerery = [headTubeTopy,stemClampy];

% Grip
gripx = handlex - (barWidth / 2 - 100) * sind(barSweep);
gripy = handley + barRise;