%% Housekeeping
clc; clear; close all;
run("MTBDesign_GeometryGraph.m");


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
partNames = ["frontWheelTire","rearWheelTire","fork","shockLinkage", ...
    "drivetrain","frame","brakes","saddle","dropperPost","cockpit",...
    "other"];
partMass  = [2.078,2.274,2.04,0.31,2.1,4.31,0.9,0.3,0.6,0.55,0.325];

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

% Joints
joint = ["Knee","Ankle","Shoulder","Elbow","Wrist","HeadCenter"];
position = [172,540;62,144;46,1262;193,967;384,786;175,1415];

for i = 1:length(joint)
    rider.jointPos.(joint(i)) = position(i,:);
end

% Knuckles
armVector = [gripx,gripy] - rider.jointPos.Elbow;
armVectorMag = norm(armVector);
armUnitVector = armVector / armVectorMag;
rider.jointPos.Knuckles = 0.8 * rider.measure.HandLength * armUnitVector + rider.jointPos.Wrist;

% Hip
rider.jointPos.Hip = [saddlex,rider.measure.HipHeight];

% Ball of Foot
crankAng = 20; % deg
rider.jointPos.BallOfFoot = crankLength * [cosd(crankAng),sind(crankAng)] + [0,20];


%% Finding CG
% CG Location Fraction
cgSegment = ["Trunk","UpperArm","Forearm","Hand","Thigh","Shank","Foot","HeadNeck"];
cgLocFrac = [0.5,0.436,0.430,0.506,0.433,0.433,0.5,NaN];
jointA = ["Hip","Shoulder","Elbow","Wrist","Hip","Knee"];
jointB = ["Shoulder","Elbow","Wrist","Knuckles","Knee","Ankle","BallOfFoot"];

for i = 1:length(cgSegment)
    rider.cg.loc.(cgSegment(i)) = cgLocFrac(i);
end

for i = 1:length(jointA)
    rider.cg.jointA.(jointA(i)) = rider.jointPos.(jointA(i));
    rider.cg.jointB.(jointB(i)) = rider.jointPos.(jointB(i));
end

% CG Per Segment
