run('RoadBikeModel.m');
netMass = riderMass + bikeMass;
totalCG = (riderMass*CG + bikeMass*bikeCG)/netMass;
CG_x = totalCG(1);
CG_y = totalCG(2);
%whipple conv
whippleBBHeight = wheelR - bbDrop; %rel to groudn
wheelbase = frontAx(1) - rearAx(1);
whippleConv = @(p) [(p(1)-rearAx(1))/1000; -(p(2)+bbHeight)/1000]; %mm, from whipple model lit meeijard
steerTilt = deg2rad(90-headAng); %steer axis titl from vert
steerDirection = [sin(steerTilt); cos(steerTilt)]; %unit vector down steer axis

%% engine + options
addpath(fileparts(mfilename('fullpath'))); %folder with whipple_pull_force_abcd.m (this repo)
runBenchmarkCheck = true; %verify engine against Meijaard 2007 first
g = 9.81; %m/s^2

%% speeds
speedSweep = linspace(0.1, 15, 600); %forward speeds, m/s
turnSpeeds = [2 4 6 8 10 12]; %m/s
turnRadii = [10 20 50]; %m

%% rear wheel parts (700c, 28 mm tire) -- estimates, weigh real parts later
rimRadius = 311; %mm, 700c rim (622 bead seat / 2)
rearRimMass = 0.45; %kg
rearSpokeMass = 0.15; %kg, spokes + nipples
rearHubMass = 0.28; %kg, 12x142 thru axle hub
rearTireMass = 0.25; %kg, 28 mm tire
rearSealantMass = 0.05; %kg, tube or sealant
rearRotorMass = 0.12; %kg, 160 mm rotor
cassetteMass = 0.30; %kg, placeholder until custom cassette
rearTireHeight = 28; %mm

%% front wheel parts
frontRimMass = 0.45; %kg
frontSpokeMass = 0.15; %kg
frontHubMass = 0.13; %kg, 12x100 thru axle hub
frontTireMass = 0.25; %kg
frontSealantMass = 0.05; %kg
frontRotorMass = 0.12; %kg, 160 mm rotor
frontTireHeight = 28; %mm

%% rear wheel R: mass + inertia (thin rings about the axle)
rearTireRadius = (rimRadius + 0.75*rearTireHeight)/1000; %m, where tire mass sits
rearWheelMass = rearRimMass + rearSpokeMass + rearHubMass + rearTireMass + rearSealantMass + rearRotorMass + cassetteMass;
rearIyy = rearRimMass*(rimRadius/1000)^2 + rearSpokeMass*(rimRadius/1000)^2/3 + rearTireMass*rearTireRadius^2 + rearSealantMass*rearTireRadius^2 + rearRotorMass*0.07^2 + cassetteMass*0.035^2; %spin inertia, kg m^2
rearIxx = rearIyy/2; %about a diameter (flat wheel)

%% front wheel F
frontTireRadius = (rimRadius + 0.75*frontTireHeight)/1000; %m
frontWheelMass = frontRimMass + frontSpokeMass + frontHubMass + frontTireMass + frontSealantMass + frontRotorMass;
frontIyy = frontRimMass*(rimRadius/1000)^2 + frontSpokeMass*(rimRadius/1000)^2/3 + frontTireMass*frontTireRadius^2 + frontSealantMass*frontTireRadius^2 + frontRotorMass*0.07^2; %kg m^2
frontIxx = frontIyy/2;
wheelRadiusM = wheelR/1000; %m, Whipple rR and rF

%% front frame H parts -- estimates, weigh real parts later
forkMass = 0.90; %kg, aluminum fork incl. steerer + axle (about 0.45 carbon)
stemMass = 0.12; %kg
barMass = 0.25; %kg
controlsMass = 0.45; %kg, hydraulic shift/brake levers + tape
caliperMass = 0.13; %kg, flat mount front caliper
barWidth = 420; %mm
forkLegHalf = 50; %mm, half spacing of fork legs (100 mm hub)

%% part positions (mm, bb origin, y up)
forkCG = (htBot + frontAx)/2; %fork cg about halfway down the fork
stemCG = (htTop + hands)/2; %stem cg between steerer and bars
barCG = hands; %bar + hoods
caliperCG = frontAx + [-50 60]; %caliper behind the fork leg, estimated point CHANGE WHEN CAD UPDATES

%% fork inertia: slender rod along the fork + two legs spread sideways
forkVec = toWhipple(frontAx) - toWhipple(htBot); %fork direction, whipple frame (m)
forkLen = norm(forkVec); %m
forkDir = forkVec/forkLen; %unit vector x,z
forkRodI = forkMass*forkLen^2/12; %rod about its own cg
forkSpreadI = forkMass*(forkLegHalf/1000)^2; %legs offset sideways