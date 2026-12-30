%% Housekeeping
clc;
% Body B (Whipple rear frame + rider): everything that does not steer or spin.
% Excludes rear wheel + cassette (R), front wheel (F), fork + cockpit (H).
% Uses the rider pose and frame currently in the workspace (seated, last pose).


%% Inputs
% Lateral Rider Dimensions [mm]
hipJointHalfWidth = 85; % hip joint center to body centerline
stanceHalfWidth = 137; % pedal/foot center to bike centerline (crank Q-factor/2 + pedal offset)
biacromialBreadth = 411; % shoulder (acromion) to shoulder breadth

% Radii of Gyration (de Leva 1996, male), fraction of segment length
% columns: [about AP axis (in-plane, perp. to segment), about ML axis (pitch), about long axis]
rhoSeg.HeadNeck = [0.303,0.315,0.261];
rhoSeg.Trunk = [0.328,0.306,0.169];
rhoSeg.UpperArm = [0.285,0.269,0.158];
rhoSeg.Forearm = [0.276,0.265,0.121];
rhoSeg.Hand = [0.628,0.513,0.401];
rhoSeg.Thigh = [0.329,0.329,0.149];
rhoSeg.Shank = [0.251,0.246,0.102];
rhoSeg.Foot = [0.257,0.245,0.124];

% Slender Rod (tubes, posts)
rhoRod = [1 / sqrt(12),1 / sqrt(12),0];

% Grip lateral position (same as GeometryCalculation grip) [mm]
gripHalfWidth = barWidth / 2 - 100;

% Whipple frame: origin at rear contact patch, x forward, z down [m]
toW = @(p) [(p(1) - RPos(1)) / 1000, -(p(2) + hBB) / 1000];


%% Rider Segments
% Segment table: name, mass key, joint A, joint B, side (+1 / -1 / 0)
segName = ["HeadNeck","Trunk", ...
    "UpperArmR","ForearmR","HandR","UpperArmL","ForearmL","HandL", ...
    "Thigh","Shank","Foot","BackThigh","BackShank","BackFoot"];
segKey = ["HeadNeck","Trunk", ...
    "UpperArm","Forearm","Hand","UpperArm","Forearm","Hand", ...
    "Thigh","Shank","Foot","Thigh","Shank","Foot"];
segA = ["Shoulder","Hip", ...
    "Shoulder","Elbow","Wrist","Shoulder","Elbow","Wrist", ...
    "Hip","Knee","Ankle","Hip","BackKnee","BackAnkle"];
segB = ["HeadCenter","Shoulder", ...
    "Elbow","Wrist","Knuckles","Elbow","Wrist","Knuckles", ...
    "Knee","Ankle","BallOfFoot","BackKnee","BackAnkle","BackBallOfFoot"];
segSide = [0,0, 1,1,1,-1,-1,-1, 1,1,1,-1,-1,-1];

% CG keys used in CGCalculation (arms share one CG per segment)
segCGKey = ["HeadNeck","Trunk", ...
    "UpperArm","Forearm","Hand","UpperArm","Forearm","Hand", ...
    "Thigh","Shank","Foot","BackThigh","BackShank","BackFoot"];

% Lateral position along each limb chain (linear in chain length) [mm]
armChain = [rider.jointPos.Shoulder; rider.jointPos.Elbow; rider.jointPos.Wrist; rider.jointPos.Knuckles];
armLen = [0; cumsum(vecnorm(diff(armChain),2,2))];
armY = @(s) biacromialBreadth / 2 + (gripHalfWidth - biacromialBreadth / 2) * s / armLen(end);

legChain = [rider.jointPos.Hip; rider.jointPos.Knee; rider.jointPos.Ankle; rider.jointPos.BallOfFoot];
legLen = [0; cumsum(vecnorm(diff(legChain),2,2))];
backLegChain = [rider.jointPos.Hip; rider.jointPos.BackKnee; rider.jointPos.BackAnkle; rider.jointPos.BackBallOfFoot];
backLegLen = [0; cumsum(vecnorm(diff(backLegChain),2,2))];
legY = @(s,Ltot) hipJointHalfWidth + (stanceHalfWidth - hipJointHalfWidth) * s / Ltot;

% Parts Table [m, xW, zW, Ixx, Iyy, Izz, Ixz] (own-CoM inertias, W-frame)
partsRider = zeros(length(segName),7);

for i = 1:length(segName)
    % Segment ends and CG [mm]
    pA = rider.jointPos.(segA(i));
    pB = rider.jointPos.(segB(i));
    pCG = rider.cg.segmentCG.(segCGKey(i));
    mSeg = rider.mass.(segKey(i));

    % Segment length used by de Leva [m]
    if segKey(i) == "HeadNeck"
        Lseg = 2 * norm(pB - pA) / 1000; % head CoM ~50% of vertex - C7 length
    elseif segKey(i) == "Foot"
        Lseg = rider.measure.FootLength / 1000; % de Leva foot = heel to toe tip
    else
        Lseg = norm(pB - pA) / 1000;
    end

    % Unit vector along segment, W-frame
    eW = toW(pB) - toW(pA);
    eW = eW / norm(eW);

    % Own-CoM inertia
    Iseg = segmentInertia(mSeg,Lseg,eW,rhoSeg.(segKey(i)));

    % Lateral offset of segment CG [m]
    if segSide(i) == 0
        ySeg = 0;
    elseif any(segKey(i) == ["UpperArm","Forearm","Hand"])
        k = find(armChain(:,1) == pA(1) & armChain(:,2) == pA(2));
        sCG = armLen(k) + norm(pCG - pA);
        ySeg = armY(sCG) / 1000;
    elseif startsWith(segName(i),"Back")
        k = find(backLegChain(:,1) == pA(1) & backLegChain(:,2) == pA(2));
        sCG = backLegLen(k) + norm(pCG - pA);
        ySeg = legY(sCG,backLegLen(end)) / 1000;
    else
        k = find(legChain(:,1) == pA(1) & legChain(:,2) == pA(2));
        sCG = legLen(k) + norm(pCG - pA);
        ySeg = legY(sCG,legLen(end)) / 1000;
    end

    % Lateral parallel-axis terms (B CoM sits on the centerline)
    Iseg(1) = Iseg(1) + mSeg * ySeg^2; % roll
    Iseg(3) = Iseg(3) + mSeg * ySeg^2; % yaw

    partsRider(i,:) = [mSeg, toW(pCG), Iseg];
end


%% Bike Parts in B
% Frame tubes (same mass split and end points as CGCalculation)
partsFrame = zeros(length(tube),7);

for i = 1:length(tube)
    mTube = bike.frame.(tube(i)).mass;
    Ltube = bike.frame.(tube(i)).length / 1000;
    eW = toW(tubeB(i,:)) - toW(tubeA(i,:));
    eW = eW / norm(eW);
    partsFrame(i,:) = [mTube, toW(bike.frame.(tube(i)).cg), segmentInertia(mTube,Ltube,eW,rhoRod)];
end

% Dropper post (rod from seat tube top to saddle)
DPa = [seatTubeToSaddlex(1),seatTubeToSaddley(1)];
DPb = [seatTubeToSaddlex(2),seatTubeToSaddley(2)];
eDP = toW(DPb) - toW(DPa);
LDP = norm(DPb - DPa) / 1000;
partsPost = [bike.mass.DropperPost, toW((DPa + DPb) / 2), ...
    segmentInertia(bike.mass.DropperPost,LDP,eDP / norm(eDP),rhoRod)];

% Point masses (own inertia ~ 0)
pointName = ["ShockLinkage","CrankChain","Saddle","Other"];
partsPoint = zeros(length(pointName),7);

for i = 1:length(pointName)
    partsPoint(i,:) = [bike.mass.(pointName(i)), toW(bike.cgLoc.(pointName(i))), 0, 0, 0, 0];
end

% Rear brake caliper (half of brake mass, at rear axle; rotor spins with R)
partsBrake = [bike.mass.Brakes / 2, toW(RPos), 0, 0, 0, 0];


%% Combine Body B
partsB = [partsRider; partsFrame; partsPost; partsPoint; partsBrake];
B = combineParts(partsB);


%% Results
fprintf("\n============== MTB DESIGN - INERTIA (BODY B) ==============\n");
fprintf("Mass:            %.2f kg (rider %.2f, bike parts %.2f)\n", B.m, sum(partsRider(:,1)), ...
    B.m - sum(partsRider(:,1)));
fprintf("IBxx:            %.3f kg m^2 (roll)\n", B.Ixx);
fprintf("IByy:            %.3f kg m^2 (pitch)\n", B.Iyy);
fprintf("IBzz:            %.3f kg m^2 (yaw)\n", B.Izz);
fprintf("IBxz:            %.3f kg m^2\n", B.Ixz);
fprintf("(about B CoM, W-frame)\n");
fprintf("===========================================================\n");


%% Local Functions
function I = segmentInertia(m,L,eW,rho)
% Own-CoM inertia [Ixx Iyy Izz Ixz] of a segment lying in the x-z plane.
% rho = [about in-plane perpendicular axis, about lateral (y) axis, about long axis]
% Ixz uses the -integral(x z dm) convention of Meijaard 2007 (z down).
It = m * (rho(1) * L)^2; % in-plane perpendicular axis
Iy = m * (rho(2) * L)^2; % lateral axis (pitch)
Il = m * (rho(3) * L)^2; % long axis
ex = eW(1); ez = eW(2);
I = [Il * ex^2 + It * ez^2, Iy, Il * ez^2 + It * ex^2, (Il - It) * ex * ez];
end

function S = combineParts(P)
% Combine parts [m, x, z, Ixx, Iyy, Izz, Ixz] (own-CoM inertias, W-frame)
% into one body via parallel-axis theorem. Ixz uses the -integral(x z dm)
% convention of Meijaard 2007 (z down).
S.m = sum(P(:,1));
S.x = sum(P(:,1) .* P(:,2)) / S.m;
S.z = sum(P(:,1) .* P(:,3)) / S.m;
dx = P(:,2) - S.x; dz = P(:,3) - S.z;
S.Ixx = sum(P(:,4) + P(:,1) .* dz.^2);
S.Iyy = sum(P(:,5) + P(:,1) .* (dx.^2 + dz.^2));
S.Izz = sum(P(:,6) + P(:,1) .* dx.^2);
S.Ixz = sum(P(:,7) - P(:,1) .* dx .* dz);
end