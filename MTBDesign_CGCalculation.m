%% Houskeeping
clc; clear; close all;


%% Rider
% Vectors
part = ["headNeck","trunk","upperArm","forearm","hand","thigh","shank",...
    "foot"];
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


%% Bike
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