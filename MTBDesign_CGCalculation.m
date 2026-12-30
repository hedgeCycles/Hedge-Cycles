%% Housekeeping
% clc; clear; close all;
% run("MTBDesign_GeometryCalculation.m");


%% Rider Mass
% Vectors
part = ["HeadNeck","Trunk","UpperArm","Forearm","Hand","Thigh","Shank",...
    "Foot"];
fractions = [0.081,0.497,0.028,0.016,0.006,0.1,0.0465,0.0145];

% Mass Fractions
for i = 1:length(part)
    rider.frac.(part(i)) = fractions(i);
end

% Mass [kg]
rider.totalMass = 68.0389;
for i = 1:length(part)
    rider.mass.(part(i)) = rider.frac.(part(i)) * rider.totalMass;
end


%% Bike Mass
% Vectors
partNames = ["FrontWheelTire","RearWheelTire","Fork","ShockLinkage", ...
    "CrankChain","Cassette","Frame","Brakes","Saddle","DropperPost","Cockpit",...
    "Other"];
partMass = [2.078,2.274,2.04,0.31,1.15,0.95,4.31,0.9,0.3,0.6,0.55,0.325];

% Mass [kg]
bike.totalMass = sum(partMass);
for i = 1:length(partNames)
    bike.mass.(partNames(i)) = partMass(i);
end


%% Rider Anthropometrics
% Measurement and Segment Lengths [mm] - ANSUR II 35th Percentile Male
s = 1727; % 5'8"
measurement = ["Inseam","HipHeight","KneeHeight","AnkleHeight","FootLength",...
    "HeelToBall","ShoulderHeight","UpperArm","Forearm","HandLength"];
measurementValue = [829,883,482,72,267,198,1415,329,263,190];
segment = ["Lth","Lsh","Lt","Lua","Lfg","ha","ab"];
segmentLength = [401,410,532,329,349,82,139];

for i = 1:length(measurement)
    rider.measure.(measurement(i)) = measurementValue(i);
end

for i = 1:length(segment)
    rider.segment.(segment(i)) = segmentLength(i);
end

% Fit
saddleHeight = 0.883 * rider.measure.Inseam;
crankLength = 0.2 * rider.measure.Inseam;

% Pose Assumptions
crankAng   = 0;    % [deg] crank angle from horizontal (0 = level)
footAng    = 20;   % [deg] foot angle, heel up from horizontal
elbowAng   = 160;  % [deg] interior elbow angle (180 = straight arm)
headAng    = 50;   % [deg] shoulder-to-head-center angle from horizontal
headDist   = 200;  % [mm]  shoulder to head center
hipOffset  = 55;   % [mm]  saddle top to hip joint
ballOffset = 20;   % [mm]  pedal spindle to ball of foot

% Hip
if ~exist("riderPose","var")
    riderPose = "seated"; 
end
legScale = (rider.segment.Lth + rider.segment.Lsh) / 899; % paper rider leg = 899 mm (Redfield 2005)
switch riderPose
    case "seated"
        rider.jointPos.Hip = [saddlex,saddley + hipOffset];
    case "standing"   % Redfield (2005) Fig. 12, hip relative to BB [mm]
        rider.jointPos.Hip = legScale * [-183,877];
    case "hipsBack"   % Redfield (2005) Fig. 22, hips shifted back 20 cm
        rider.jointPos.Hip = legScale * [-385,845];
end

% Legs
prefix = ["","Back"];
sgn    = [1,-1];
for i = 1:length(prefix)
    pedal = sgn(i) * crankLength * [cosd(crankAng),sind(crankAng)];
    ball  = pedal + [0,ballOffset];
    ankle = ball + rider.segment.ab * [-cosd(footAng),sind(footAng)] ...
        + rider.segment.ha * [ sind(footAng),cosd(footAng)];

    [k1,k2] = circleIntersect(rider.jointPos.Hip,rider.segment.Lth, ...
        ankle,rider.segment.Lsh);
    if k1(1) > k2(1)            % knee points forward -> larger x
        knee = k1;
    else
        knee = k2;
    end

    rider.jointPos.(prefix(i) + "BallOfFoot") = ball;
    rider.jointPos.(prefix(i) + "Ankle") = ankle;
    rider.jointPos.(prefix(i) + "Knee") = knee;
end

% Shoulder
grip = [gripx,gripy];
Lua  = rider.segment.Lua;
Lfg  = rider.segment.Lfg;
shoulderToGrip = sqrt(Lua^2 + Lfg^2 - 2*Lua*Lfg*cosd(elbowAng));

[s1,s2] = circleIntersect(rider.jointPos.Hip,rider.segment.Lt,grip,shoulderToGrip);
if s1(2) > s2(2)                % shoulder above -> larger y
    rider.jointPos.Shoulder = s1;
else
    rider.jointPos.Shoulder = s2;
end

% Elbow
[e1,e2] = circleIntersect(rider.jointPos.Shoulder,Lua,grip,Lfg);
if e1(2) < e2(2)                % elbow bends down -> smaller y
    rider.jointPos.Elbow = e1;
else
    rider.jointPos.Elbow = e2;
end

% Knuckles
armVector = grip - rider.jointPos.Elbow;
armUnitVector = armVector / norm(armVector);
rider.jointPos.Wrist = rider.jointPos.Elbow + rider.measure.Forearm * armUnitVector;
rider.jointPos.Knuckles = 0.8 * rider.measure.HandLength * armUnitVector + rider.jointPos.Wrist;

% Head Center
rider.jointPos.HeadCenter = rider.jointPos.Shoulder + headDist * [cosd(headAng),sind(headAng)];


%% Finding Rider CG
% CG Location Fraction
cgSegment = ["Trunk","UpperArm","Forearm","Hand","Thigh","Shank","Foot", ...
    "BackThigh","BackShank","BackFoot","HeadNeck"];
cgLocFrac = [0.5,0.436,0.430,0.506,0.433,0.433,0.5,0.433,0.433,0.5,NaN];
jointA = ["Hip","Shoulder","Elbow","Wrist","Hip","Knee","Ankle", ...
    "Hip","BackKnee","BackAnkle"];
jointB = ["Shoulder","Elbow","Wrist","Knuckles","Knee","Ankle","BallOfFoot", ...
    "BackKnee","BackAnkle","BackBallOfFoot"];
for i = 1:length(cgSegment)
    rider.cg.loc.(cgSegment(i)) = cgLocFrac(i);
end
for i = 1:length(jointA)
    rider.cg.jointA.(jointA(i)) = rider.jointPos.(jointA(i));
    rider.cg.jointB.(jointB(i)) = rider.jointPos.(jointB(i));
end

% CG Per Segment
for i = 1:length(cgSegment)
    if cgSegment(i) == "HeadNeck"
        rider.cg.segmentCG.(cgSegment(i)) = rider.jointPos.HeadCenter;
    else
        rA = rider.cg.jointA.(jointA(i));
        rB = rider.cg.jointB.(jointB(i));
        fi = rider.cg.loc.(cgSegment(i));
        rider.cg.segmentCG.(cgSegment(i)) = rA + fi * (rB - rA);
    end
end

% Rider CG
riderMomentofMass = 0;
for scg = cgSegment
    if contains(scg,"Back")
        scgNew = erase(scg,"Back");
        segmentMomentofMass = rider.mass.(scgNew) * rider.cg.segmentCG.(scg);
    elseif any(scg == ["UpperArm","Forearm","Hand"])
        segMass = 2 * rider.mass.(scg);
        segmentMomentofMass = segMass * rider.cg.segmentCG.(scg);
    else
        segmentMomentofMass = rider.mass.(scg) * rider.cg.segmentCG.(scg);
    end
    riderMomentofMass = riderMomentofMass + segmentMomentofMass;
end
rider.CG = riderMomentofMass / rider.totalMass;


%% Finding Bike CG
% Tires and Wheels
bike.cgLoc.FrontWheelTire = FPos;
bike.cgLoc.RearWheelTire = RPos;

% Fork
cgLocForkx = (crownx + forkEndx) / 2;
cgLocForky = (crowny + forkEndy) / 2;
bike.cgLoc.Fork = [cgLocForkx,cgLocForky];

% Shock Linkage
if exist("RSFrame","var")
    bike.cgLoc.ShockLinkage = (SBBFrame + RSFrame) / 2;
else
    bike.cgLoc.ShockLinkage = [12,306]; % first pass, before the linkage is solved
end

% Drivetrain
bike.cgLoc.CrankChain = [0,0]; % at BB
bike.cgLoc.Cassette = RPos;

% Brakes
bike.cgLoc.FrontBrakes = FPos;
bike.cgLoc.RearBrakes = RPos;

% Saddle
bike.cgLoc.Saddle = [saddlex,saddley];

% Dropper Post
cgLocDPx = (seatTubeToSaddlex(2) + seatTubeToSaddlex(1)) / 2;
cgLocDPy = (seatTubeToSaddley(2) + seatTubeToSaddley(1)) / 2;
bike.cgLoc.DropperPost = [cgLocDPx,cgLocDPy];

% Cockpit
bike.cgLoc.Cockpit = [handlex,handley];

% Other
bike.cgLoc.Other = [0,0];

% Frame
% Tube end points [mm] (rows, BB origin)
BB    = [0,0];
HTtop = Htop(:)';
HTbot = Hbot(:)';
STend = STtop(:)';
TTend = [topTubeAttachmentx,topTubeAttachmenty];
RAxle = RPos(:)';
if exist("SSRFrame","var")
    SSRocker = SSRFrame;
else
    SSRocker = [-131,364]; % first pass, before the linkage is solved
end

% Tube table: name, end A, end B, count (stays come in pairs)
tube   = ["DownTube","TopTube","SeatTube","HeadTube","Chainstay","Seatstay"];
tubeA  = [BB; TTend; BB; HTtop; BB; RAxle];
tubeB  = [HTbot; HTtop; STend; HTbot; RAxle; SSRocker];
nTube  = [1,1,1,1,2,2];

% Length-weighted mass per tube
tubeLength = vecnorm(tubeB - tubeA, 2, 2)';           % [mm]
tubeMass   = bike.mass.Frame * (nTube .* tubeLength) / sum(nTube .* tubeLength);   % [kg]

% CG per tube (midpoint) and frame CG
frameMoment = [0,0];
for i = 1:length(tube)
    bike.frame.(tube(i)).length = tubeLength(i);
    bike.frame.(tube(i)).mass   = tubeMass(i);
    bike.frame.(tube(i)).cg     = (tubeA(i,:) + tubeB(i,:)) / 2;
    frameMoment = frameMoment + tubeMass(i) * bike.frame.(tube(i)).cg;
end
bike.cgLoc.Frame = frameMoment / bike.mass.Frame;

% Bike CG
bikeMomentofMass = 0;
bikeParts = string(fieldnames(bike.cgLoc));
for i = 1:length(bikeParts)
    part = bikeParts(i);
    r = bike.cgLoc.(part)(:)';  
    if contains(part,"Brakes")
        partMomentofMass = r * bike.mass.Brakes / 2;
    else
        partMomentofMass = r * bike.mass.(part);
    end
    bikeMomentofMass = bikeMomentofMass + partMomentofMass;
end
bike.CG = bikeMomentofMass / bike.totalMass;


%% Finding Overall CG
% CG Calculation
CG = (riderMomentofMass + bikeMomentofMass) / (bike.totalMass + rider.totalMass);

% Displaying CG
%clc;
fprintf("\n============== MTB DESIGN - CENTER OF GRAVITY ==============\n");
fprintf("RIDER:   (%.4f, %.4f) mm\n",rider.CG(1),rider.CG(2));
fprintf("BIKE:    (%.4f, %.4f) mm\n",bike.CG(1),bike.CG(2));
fprintf("OVERALL: (%.4f, %.4f) mm\n",CG(1),CG(2));


%% Local Functions
function [P1,P2] = circleIntersect(C1,r1,C2,r2)
v = C2 - C1;
d = norm(v);
a  = (r1^2 - r2^2 + d^2) / (2*d);
h  = sqrt(r1^2 - a^2);
P0 = C1 + a * v / d;
n  = [-v(2), v(1)] / d;
P1 = P0 + h * n;
P2 = P0 - h * n;
end