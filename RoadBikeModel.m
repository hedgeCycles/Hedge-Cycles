%% 
% All lengths in mm, all angles in degrees.
% (0,0) is the bottom bracket (where the cranks spin). x = forward, y = up.
clear; clc; close all;

%% FRAME NUMBERS
stack     = 565;   % BB up to top of head tube
reach     = 385;   % BB forward to top of head tube
headAng   = 73;    % head tube angle
seatAng   = 73.5;  % seat tube angle
headLen   = 150;   % head tube length
seatLen   = 540;   % seat tube length
chainstay = 440;   % BB to rear axle
bbDrop    = 75;    % how far the BB sits below the axles
forkOff   = 45;    % fork offset (rake)
wheelR    = 340;   % wheel + tire radius
crankLen  = 172.5; % crank length
%% 

%% RIDER NUMBERS (ANSUR II, average man. Swap in any percentile.)
thigh    = 408;    % trochanterion height - femoral epicondyle height
shin     = 418;    % femoral epicondyle height - ankle bone height
torso    = 540;    % acromial (shoulder) height - trochanterion (hip) height
upperArm = 335;    % acromion-radiale length
foreArm  = 348;    % forearm-to-center-of-grip length
inseam   = 845;    % crotch height

%% Sitting values
saddleH    = 720;  % BB to top of saddle, measured along the seat tube
crankAng   = 90;   % 0 = pedal at top, 90 = pedal forward, 180 = bottom
torsoAng   = 45;   % torso lean, 0 = flat, 90 = bolt upright
stemPlusBar = 180; % how far the hands sit in front of the head tube top
handsUp     = 40;  % how far the hands sit above the head tube top
riderMass   = 80; % kg
pedalFrac   = 10/9.81;  %fraction approximating loads on pedals, Costes et al. 2015, fig 2a "increasing power output and movement optimization in cycling"

%% FIND ALL THE POINTS
BB      = [0 0];
htTop   = [reach stack];
htBot   = htTop + headLen*[cosd(headAng) -sind(headAng)];
stTop   = seatLen*[-cosd(seatAng) sind(seatAng)];
rearAx  = [-sqrt(chainstay^2 - bbDrop^2) bbDrop];
% front axle: go down the steering line, then forward by the fork offset, until axle height
down    = [cosd(headAng) -sind(headAng)];
fwd     = [sind(headAng) cosd(headAng)];
L       = (bbDrop - htBot(2) - forkOff*fwd(2)) / down(2);
frontAx = htBot + L*down + forkOff*fwd;

saddle = saddleH*[-cosd(seatAng) sind(seatAng)];
hip    = saddle + [0 70];                          % hip joint sits a bit above the saddle
pedal  = crankLen*[sind(crankAng) cosd(crankAng)];
ankle  = pedal + [-100 80];                        % ankle sits behind and above the pedal
hands  = htTop +[stemPlusBar handsUp];
shoulder = hip + torso*[cosd(torsoAng) sind(torsoAng)];

% knee: the point that is "thigh" from the hip and "shin" from the ankle (two circles meeting)
d = norm(ankle - hip); a = (thigh^2 - shin^2 + d^2)/(2*d); h = sqrt(max(thigh^2 - a^2, 0));
e = (ankle - hip)/d;  knee = hip + a*e + h*[-e(2) e(1)];      % pick the forward solution
if d > thigh + shin, disp('WARNING: leg too short to reach the pedal. Lower the saddle.'); end

% second leg: same trick, pedal on the opposite side of the crank (crankAng + 180)
pedal2 = crankLen*[sind(crankAng+180) cosd(crankAng+180)];
ankle2 = pedal2 + [-100 80];
d3 = norm(ankle2 - hip); a3 = (thigh^2 - shin^2 + d3^2)/(2*d3); h3 = sqrt(max(thigh^2 - a3^2, 0));
e3 = (ankle2 - hip)/d3;  knee2 = hip + a3*e3 + h3*[-e3(2) e3(1)];
if d3 > thigh + shin, disp('WARNING: second leg too short to reach its pedal.'); end

% elbow: same trick between shoulder and hands
d2 = norm(hands - shoulder); a2 = (upperArm^2 - foreArm^2 + d2^2)/(2*d2); h2 = sqrt(max(upperArm^2 - a2^2, 0));
e2 = (hands - shoulder)/d2;  elbow = shoulder + a2*e2 + h2*[e2(2) -e2(1)];  % pick the lower solution
if d2 > upperArm + foreArm, disp('WARNING: arms too short to reach the bars. Less reach or more upright torso.'); end

%% WHOLE-BODY CG + CONTACT LOADS
% Segment data: Dempster (1955) as tabulated in Winter (2009) Table 4.1.
% columns: name, mass fraction of body, start point, end point, CG fraction from start
S = {'trunk+head+neck', 0.578,  hip,      shoulder, 0.660;
     'upper arms (2)',  0.056,  shoulder, elbow,    0.436;
     'forearm+hand (2)',0.044,  elbow,    hands,    0.682;
     'thigh 1',         0.100,  hip,      knee,     0.433;
     'thigh 2',         0.100,  hip,      knee2,    0.433;
     'shank 1',         0.0465, knee,     ankle,    0.433;
     'shank 2',         0.0465, knee2,    ankle2,   0.433;
     'foot 1',          0.0145, ankle,    pedal,    0.500;
     'foot 2',          0.0145, ankle2,   pedal2,   0.500};
m = [S{:,2}]';                                  % mass fractions (add up to 1.000)
segCG = zeros(size(S,1), 2);
for i = 1:size(S,1)
    segCG(i,:) = S{i,3} + S{i,5}*(S{i,4} - S{i,3});   % start + fraction*(end - start)
end
CG = (m' * segCG) / sum(m);                     % mass-weighted average = whole-body CG

% Contact loads (2D statics, vertical forces only, rider = rigid body)
% 3 unknowns (saddle, bars, pedal), 2 equations -> pedal force is an input (pedalFrac)
W  = riderMass*9.81;                            % body weight, N
Fp = pedalFrac*W;                               % pedal (on the drawn pedal)
xs = saddle(1);  % take moments about the saddle contact
ys = saddle(2);
slope = -0.30:0.01:0.30;
theta = atan(slope);
Fh = (W*cos(theta)*(CG(1)-xs) - W*sin(theta)*(CG(2)-ys) - Fp*(pedal(1)-xs)) / (hands(1)-xs);
Fs = W*cos(theta) - Fp - Fh;
if Fs < 0, disp('WARNING: negative saddle force. Rider would lift off the saddle (standing case).'); end
if Fh < 0, disp('NOTE: negative bar force = rider pulling up on the bars (seen in Costes et al. 2015 at high power).'); end
plot(slope*100, Fs, slope*100, Fh); legend('saddle','bars'); xlabel('slope %'); ylabel('N')

%CG optimization script, runs through diff geometry sweeps
bikeMass = 11.3; %kg, 25lb mass target
bikeCG = [0,150]; %placeholder cg for time being, iterate as cad is done
chainstaySweep = 420:5:450; %420mm is smallest
BBdropSweep = 60:5:80; %bbdrop sweep
avgSlope = 0.06; %approximated avg 6% climb
climbSlope =0.2; %approximated 20% worst climb case
targetWeightDist =0.4; %want weight to lean backwards slightly, fronts take more load
pedalHalfThickness = 10; %mm
pedalGroundClearance = 80; %mm
results = [];
for chainstayTry = chainstaySweep
    for BBdropTry = BBdropSweep
        rearAxleTry = [-sqrt(chainstayTry^2-BBdropTry^2) BBdropTry]; %pythagorean
        forkDist = (BBdropTry - htBot(2)-forkOff*fwd(2))/down(2); %dist steer axis to axle hieght
        frontAxleTry = htBot + forkDist*down + forkOff*fwd; 
        groundTry = BBdropTry - wheelR; 
        %bike+human cg calcs
        totalCG = (riderMass*CG + bikeMass*bikeCG)/(riderMass+bikeMass);
        rearToCG = totalCG(1) - rearAxleTry(1);
        cgToFront = frontAxleTry(1) - totalCG(1);
        cgHeight  = totalCG(2) - groundTry;
        wheelbaseTry = rearToCG + cgToFront;
        
        pedalClearance = (wheelR -BBdropTry) - crankLen -pedalHalfThickness;

        frontWeightDist = @(slope) (rearToCG*cos(atan(slope))-cgHeight*sin(atan(slope)))/ wheelbaseTry;
        
        results(end+1,:) = [chainstayTry BBdropTry wheelbaseTry cgHeight pedalClearance frontWeightDist(0) frontWeightDist(avgSlope) frontWeightDist(climbSlope) rearToCG/cgHeight cgToFront/cgHeight];
    end
end
resultsTable = array2table(results, 'VariableNames', {'chainstay','BBdrop','wheelbase','cgHeight','pedalClearance','weightDistFlat','weightDistAvg','weightDistClimb','liftSlope','pitchSlope'});
passes = resultsTable.liftSlope >= 1.5*climbSlope & resultsTable.weightDistClimb >= 0.20 & resultsTable.pitchSlope >= 0.50 & resultsTable.pedalClearance >= pedalGroundClearance;
goodDesigns = resultsTable(passes,:);
goodDesigns.weightDistError = abs(goodDesigns.weightDistAvg - targetWeightDist); %how far off target split
bestDesigns = sortrows(goodDesigns, {'weightDistError','cgHeight'}); %closest to target split, then lowest cg
disp(bestDesigns(1:min(5,height(bestDesigns)), :))
%disp(resultsTable(:, {'chainstay','BBdrop','weightDistAvg','weightDistClimb'})) %full sweep passes
if isempty(bestDesigns), disp('NO DESIGNS PASS, check disp(resultsTable) to see which check fails'); end

%% DRAW (just lines)
figure('Color','w'); hold on; axis equal; grid on;
t = linspace(0, 2*pi, 100);
plot(rearAx(1) + wheelR*cos(t), rearAx(2) + wheelR*sin(t), 'Color', [.7 .7 .7]);    % wheels
plot(frontAx(1) + wheelR*cos(t), frontAx(2) + wheelR*sin(t), 'Color', [.7 .7 .7]);
seg = @(P, Q, c) plot([P(1) Q(1)], [P(2) Q(2)], c, 'LineWidth', 3);
seg(BB, stTop, 'y');  seg(stTop, htTop, 'y');  seg(BB, htBot, 'y');  seg(htBot, htTop, 'y');   % front triangle
seg(BB, rearAx, 'g'); seg(stTop, rearAx, 'g');                                                  % rear triangle
seg(htBot, frontAx, 'b'); seg(stTop, saddle, 'b'); seg(htTop, hands, 'b'); seg(BB, pedal, 'b'); % fork, post, stem, crank
seg(hip, knee2, 'm'); seg(knee2, ankle2, 'm'); seg(ankle2, pedal2, 'm'); seg(BB, pedal2, 'b');    % far leg + crank (magenta)
seg(hip, knee, 'r'); seg(knee, ankle, 'r'); seg(ankle, pedal, 'r');                            % leg
seg(hip, shoulder, 'r'); seg(shoulder, elbow, 'r'); seg(elbow, hands, 'r');                    % torso + arm
plot(shoulder(1) + 60, shoulder(2) + 120, 'ro', 'MarkerSize', 25);                                % head
plot([-800 1000], [bbDrop - wheelR, bbDrop - wheelR], 'Color', [.8 .8 .8]);                       % ground
plot(segCG(:,1), segCG(:,2), 'c.', 'MarkerSize', 14);                                             % segment CGs
plot(CG(1), CG(2), 'ko', 'MarkerSize', 12, 'MarkerFaceColor', 'y');                              % whole-body CG
text(CG(1)+25, CG(2), 'rider CG', 'FontSize', 9);
title('Yellow/green = frame, Blue = parts, Red/magenta = rider, yellow dot = rider CG'); xlabel('x (mm)'); ylabel('y (mm)');

%% DIMENSIONS (outside the bike) + NODE TABLE
dc = [1 0.55 0.2];               % orange dimensions
tc = [0.85 0.85 0.85];           % light grey text
yG = bbDrop - wheelR;            % ground height
xR = frontAx(1) + wheelR + 80;   % right margin (stack)
xL = rearAx(1) - wheelR - 80;    % left margin (BB drop)
yT = stack + 200;                % top margin (reach)
yB = yG - 80;                    % bottom margin (wheelbase)
xlim([xL-260, xR+260]);  ylim([yB-120, max(shoulder(2)+250, yT+150)]);

dl = @(P,Q) plot([P(1) Q(1)],[P(2) Q(2)],'-','Color',dc,'LineWidth',1.3);   % dimension line
ex = @(P,Q) plot([P(1) Q(1)],[P(2) Q(2)],':','Color',dc,'LineWidth',0.8);   % extension line
dt = @(P,s,ha) text(P(1),P(2),s,'Color',dc,'FontSize',10,'FontWeight','bold','HorizontalAlignment',ha);

ex(htTop,[xR stack]); ex(BB,[xR 0]); dl([xR 0],[xR stack]);                 % stack (right)
dt([xR+20 stack/2], sprintf('stack %.0f',stack), 'left');
ex([0 stack],[0 yT]); ex(htTop,[reach yT]); dl([0 yT],[reach yT]);         % reach (top)
dt([reach/2 yT+40], sprintf('reach %.0f',reach), 'center');
ex(rearAx,[xL bbDrop]); ex(BB,[xL 0]); dl([xL 0],[xL bbDrop]);             % BB drop (left)
dt([xL-20 bbDrop/2], sprintf('BB drop %.0f',bbDrop), 'right');
ex(rearAx,[rearAx(1) yB]); ex(frontAx,[frontAx(1) yB]); dl([rearAx(1) yB],[frontAx(1) yB]);   % wheelbase (bottom)
dt([(rearAx(1)+frontAx(1))/2 yB-45], sprintf('wheelbase %.0f', frontAx(1)-rearAx(1)), 'center');

% numbered nodes + coordinate table (top-left)
N = {'BB',BB; 'ST top',stTop; 'HT top',htTop; 'HT bot',htBot; 'Rear axle',rearAx; 'Front axle',frontAx};
rows = cell(size(N,1),1);
for i = 1:size(N,1)
    P = N{i,2};
    plot(P(1),P(2),'o','MarkerSize',15,'MarkerFaceColor',[.15 .15 .15],'MarkerEdgeColor',dc,'LineWidth',1.5);
    text(P(1),P(2),num2str(i),'Color',dc,'FontSize',8,'FontWeight','bold','HorizontalAlignment','center');
    rows{i} = sprintf('%d  %-10s %6.0f %6.0f', i, N{i,1}, P(1), P(2));
end
a = axis;
text(a(1)+30, a(4)-30, [{'#  node            x      y'}; rows], 'FontName','Consolas', ...
     'FontSize',9,'Color',tc,'VerticalAlignment','top');

% angled lengths + angles (top-right)
info = {sprintf('seat tube   %4.0f', seatLen), sprintf('saddle ht   %4.0f', saddleH), ...
        sprintf('head tube   %4.0f', headLen), sprintf('chainstay   %4.0f', chainstay), ...
        sprintf('HTA %.1f°  STA %.1f°', headAng, seatAng)};
text(a(2)-30, a(4)-30, info, 'FontName','Consolas','FontSize',9,'Color',tc, ...
     'VerticalAlignment','top','HorizontalAlignment','right');

%% onshape point values
kneeBend = 180 - acosd(dot(hip - knee, ankle - knee) / (norm(hip - knee)*norm(ankle - knee)));
fprintf('Knee bend right now: %.0f deg (aim for 25-35 deg when crankAng = 180)\n', kneeBend);
fprintf('Saddle height / inseam: %.3f (rule of thumb 0.883)\n', saddleH/inseam);
fprintf('Wheelbase: %.0f mm\n', frontAx(1) - rearAx(1));
fprintf('\nRider CG: (%.0f, %.0f) mm from BB, %.0f mm above ground\n', CG, CG(2) - (bbDrop - wheelR));
fprintf('  %.0f mm above the saddle (Swearingen 1962 check: ~130 folded to ~250 upright)\n', CG(2) - saddle(2));
fprintf('\nContact loads, %.1f kg rider (W = %.0f N), pedal share %.0f%%:\n', riderMass, W, 100*pedalFrac);
[FsMax, iS] = max(Fs);   [FhMax, iH] = max(Fh);
[FsMin, jS] = min(Fs);   [FhMin, jH] = min(Fh);
fprintf('  Saddle max %6.0f N (%3.0f%% W) at %+3.0f%% slope\n', FsMax, 100*FsMax/W, 100*slope(iS));
fprintf('  Bars   max %6.0f N (%3.0f%% W) at %+3.0f%% slope\n', FhMax, 100*FhMax/W, 100*slope(iH));
fprintf('  Saddle min %6.0f N (%3.0f%% W) at %+3.0f%% slope\n', FsMin, 100*FsMin/W, 100*slope(jS));
fprintf('  Bars   min %6.0f N (%3.0f%% W) at %+3.0f%% slope\n', FhMin, 100*FhMin/W, 100*slope(jH));
fprintf('  Pedal  %6.0f N  (%2.0f%%)\n', Fp, 100*Fp/W);
fprintf('\nFrame points for your truss / Onshape (x, y):\n');
fprintf('  BB            %7.1f %7.1f\n', BB);
fprintf('  Seat tube top %7.1f %7.1f\n', stTop);
fprintf('  Head tube top %7.1f %7.1f\n', htTop);
fprintf('  Head tube bot %7.1f %7.1f\n', htBot);
fprintf('  Rear axle     %7.1f %7.1f\n', rearAx);
fprintf('  Front axle    %7.1f %7.1f\n', frontAx);