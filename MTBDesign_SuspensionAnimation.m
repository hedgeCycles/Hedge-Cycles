%% Animation Settings
fps = 60; % frames per second
saveVideo = true; % true to save the video (view only, no buttons)
videoCycles = 3; % cycles in the saved video (1 cycle = 2.3 s, loops cleanly)
videoName = "MTBDesign_SuspensionAnimation.mp4";
videoProfile = 'MPEG-4'; % if MATLAB still crashes, use 'Motion JPEG AVI' and change videoName to .avi
cropToRear = true; % true = rear-end view like the website, false = whole bike
showTrace = true; % solid trace of the axle path travelled so far

% Motion profile (same timing as the website animation)
cycleTime = 2.3; % [s] one full cycle
compressTime = 0.35; % [s] sag -> peak travel
reboundTime = 1.1; % [s] peak travel -> sag, then rests until the cycle ends
peakTravel = 0.98; % fraction of wheel travel at the bottom of each hit

% Website colors
clr.Bg = [17 17 17] / 255; % #111111 panel background
clr.White = [1 1 1]; % tubes, stays, rocker outline, pivot rings
clr.Tyre = [196 191 192] / 255; % #c4bfc0 tyre, BB ring
clr.Steel = [85 89 96] / 255; % #555960 rim, ground line
clr.Path = [111 114 123] / 255; % #6f727b dashed axle path
clr.Gold = [207 185 145] / 255; % #cfb991 Old Gold: axle, trace, readout
clr.Aged = [142 111 62] / 255; % #8e6f3e rocker fill
clr.Rush = [218 170 0] / 255; % #daaa00 shock
clr.Mute = [157 151 149] / 255; % #9d9795 labels
clr.Black = [0 0 0]; % page background behind the controls

fontName = "Arial";
if any(strcmp(listfonts, 'Montserrat')), fontName = "Montserrat"; end


%% Rear Suspension Through the Stroke
% Chosen linkage at sag (sag frame)
rot2D = @(t) [cos(t) -sin(t); sin(t) cos(t)];
RSTs = RSTChosen(:)'; % rocker - seat tube pivot (frame-fixed)
SSRs = SSRChosen(:)'; % seat stay - rocker pivot at sag
RSs = RSChosen(:)'; % rocker - shock pivot at sag
SBBs = SBBChosen(:)'; % shock - frame pivot (frame-fixed)
CSBBs = CSBB(:)'; % main pivot (frame-fixed)
CSSSs = CSSSsag(:)'; % Horst pivot at sag
As = RPosRot(:)'; % rear axle at sag

% Fixed link lengths and sag angles
Lrs = norm(RSs - RSTs);
Lcs = norm(CSSSs - CSBBs);
Lss = norm(SSRs - CSSSs);
psi0 = atan2(RSs(2) - RSTs(2), RSs(1) - RSTs(1));
phi0 = atan2(SSRs(2) - CSSSs(2), SSRs(1) - CSSSs(1));
axleOffset = As - CSSSs;
LsSag = norm(RSs - SBBs); % shock length at sag

% Sag frame -> frame coordinates (frame drawn as built)
toFrame = @(pt) (rot' * pt(:))';
RSTF = toFrame(RSTs);
SBBF = toFrame(SBBs);
CSBBF = toFrame(CSBBs);

% Solve linkage on a fine grid of shock lengths (top-out -> bottom-out)
nSolve = 400;
LsSolve = linspace(Ls, LsComp, nSolve);
RSF = nan(nSolve,2);
SSRF = nan(nSolve,2);
CSSSF = nan(nSolve,2);
AF = nan(nSolve,2);
RSPrev = RSs;
CSSSPrev = CSSSs;
for f = 1:nSolve
    % Shock eye
    [P1,P2] = circleIntersect(RSTs,Lrs,SBBs,LsSolve(f));
    if norm(P1 - RSPrev) < norm(P2 - RSPrev), RSNow = P1; else, RSNow = P2; end
    RSPrev = RSNow;

    % Rocker rotation and seat stay - rocker pivot
    psi = atan2(RSNow(2) - RSTs(2), RSNow(1) - RSTs(1)) - psi0;
    SSRNow = RSTs + (rot2D(psi) * (SSRs - RSTs)')';

    % Horst pivot
    [P1,P2] = circleIntersect(CSBBs,Lcs,SSRNow,Lss);
    if norm(P1 - CSSSPrev) < norm(P2 - CSSSPrev), CSSSNow = P1; else, CSSSNow = P2; end
    CSSSPrev = CSSSNow;

    % Rear axle
    phi = atan2(SSRNow(2) - CSSSNow(2), SSRNow(1) - CSSSNow(1)) - phi0;
    ANow = CSSSNow + (rot2D(phi) * axleOffset')';

    % Store in frame coordinates
    RSF(f,:) = toFrame(RSNow);
    SSRF(f,:) = toFrame(SSRNow);
    CSSSF(f,:) = toFrame(CSSSNow);
    AF(f,:) = toFrame(ANow);
end

% Wheel travel fraction, measured normal to the ground (line through both top-out contact patches)
r = 740 / 2; % mm, tyre radius
rimR = 622 / 2; % mm, 29" ISO bead seat radius
groundDir = (FPos(:)' - AF(1,:)) / norm(FPos(:)' - AF(1,:));
groundNrm = [-groundDir(2), groundDir(1)];
wheelTravel = (AF - AF(1,:)) * groundNrm';
travelFrac = wheelTravel / wheelTravel(end);
restFrac = interp1(LsSolve, travelFrac, LsSag); % bike rests at sag between hits
fprintf('Wheel travel: %.1f mm, sag: %.0f%%\n', wheelTravel(end), 100 * restFrac);

% Ground line under the wheels at top-out
groundPt = AF(1,:) - r * groundNrm;


%% Figure and View
if cropToRear
    % Same window as the website (1120 x 940 mm around the rear end)
    xLo = min(AF(:,1)) - r - 74;
    yLo = groundPt(2) - 46;
    viewW = 1120; viewH = 940;
else
    xLo = min(AF(:,1)) - r - 50;
    yLo = groundPt(2) - 50;
    viewW = (FPos(1) + r + 50) - xLo;
    viewH = max([headTubeTopy, saddley, handley]) + 100 - yLo;
end
figW = 952; % px
figH = 2 * round(figW * viewH / viewW / 2); % even, for MPEG-4
pxPerMm = figW / viewW;
lw = @(w) w * pxPerMm * 0.75; % website stroke width (mm) -> MATLAB points

panelW = 340; % px, control panel to the right of the view
figHt = max(figH, 440);
fig = figure('Color',clr.Black,'Position',[100 100 figW + panelW figHt],'Resize','off', ...
    'MenuBar','none','ToolBar','none','Name','Hedge Cycles - Rear Suspension','NumberTitle','off');
ax = axes(fig,'Units','pixels','Position',[1 figHt - figH + 1 figW figH],'Color',clr.Bg);
hold(ax,'on');
axis(ax,'off');
set(ax,'DataAspectRatio',[1 1 1]);
xlim(ax,[xLo, xLo + viewW]);
ylim(ax,[yLo, yLo + viewH]);
circ = linspace(0, 2 * pi, 400);


%% Static Bike (White)
% Ground
plot(ax,groundPt(1) + [-2000 4000] * groundDir(1),groundPt(2) + [-2000 4000] * groundDir(2),'Color',clr.Steel,'LineWidth',lw(3));

% Front Wheel
plot(ax,FPos(1) + (r - 7) * cos(circ),FPos(2) + (r - 7) * sin(circ),'Color',clr.Tyre,'LineWidth',lw(14));
plot(ax,FPos(1) + rimR * cos(circ),FPos(2) + rimR * sin(circ),'Color',clr.Steel,'LineWidth',lw(3));

% Frame
tubeW = lw(12);
plot(ax,[0,seatTubex],[0,seatTubey],'Color',clr.White,'LineWidth',tubeW);
plot(ax,[seatTubex,saddlex],[seatTubey,saddley],'Color',clr.White,'LineWidth',tubeW);
plot(ax,[headTubeTopx,headTubeBotx],[headTubeTopy,headTubeBoty],'Color',clr.White,'LineWidth',tubeW);
plot(ax,[0,headTubeBotx],[0,headTubeBoty],'Color',clr.White,'LineWidth',tubeW);
plot(ax,[headTubeTopx,topTubeAttachmentx],[headTubeTopy,topTubeAttachmenty],'Color',clr.White,'LineWidth',tubeW);
plot(ax,[headTubeBotx, crownx, forkEndx, FPos(1)],[headTubeBoty, crowny, forkEndy, FPos(2)],'Color',clr.White,'LineWidth',tubeW);
plot(ax,[headTubeTopx,stemClampx],[headTubeTopy,stemClampy],'Color',clr.White,'LineWidth',tubeW);
plot(ax,[stemClampx,handlex],[stemClampy,handley],'Color',clr.White,'LineWidth',tubeW);

% Bottom Bracket ring
plot(ax,34 * cos(circ),34 * sin(circ),'Color',clr.Tyre,'LineWidth',lw(6));

% Axle path (dashed, full travel)
plot(ax,AF(:,1),AF(:,2),'--','Color',clr.Path,'LineWidth',lw(4));


%% Rear Suspension (Animated)
hTrace = plot(ax,AF(1,1),AF(1,2),'Color',clr.Gold,'LineWidth',lw(4),'Visible',showTrace);
hTyre = plot(ax,AF(1,1) + (r - 7) * cos(circ),AF(1,2) + (r - 7) * sin(circ),'Color',clr.Tyre,'LineWidth',lw(14));
hRim = plot(ax,AF(1,1) + rimR * cos(circ),AF(1,2) + rimR * sin(circ),'Color',clr.Steel,'LineWidth',lw(3));
hChainstay = plot(ax,[CSBBF(1),CSSSF(1,1)],[CSBBF(2),CSSSF(1,2)],'Color',clr.White,'LineWidth',tubeW);
hSeatstay = plot(ax,[AF(1,1),CSSSF(1,1),SSRF(1,1)],[AF(1,2),CSSSF(1,2),SSRF(1,2)],'Color',clr.White,'LineWidth',tubeW);
hShock = plot(ax,[SBBF(1),RSF(1,1)],[SBBF(2),RSF(1,2)],'Color',clr.Rush,'LineWidth',lw(16));
hRocker = fill(ax,[RSTF(1),SSRF(1,1),RSF(1,1)],[RSTF(2),SSRF(1,2),RSF(1,2)],clr.Aged,'EdgeColor',clr.White,'LineWidth',lw(6));

% Pivots: black with white ring (frame-fixed, then moving)
pivotSize = (2 * 9 + 5) * pxPerMm * 0.75;
plot(ax,[CSBBF(1),RSTF(1),SBBF(1)],[CSBBF(2),RSTF(2),SBBF(2)],'o','LineStyle','none','MarkerSize',pivotSize,'MarkerFaceColor',clr.Bg * 0,'MarkerEdgeColor',clr.White,'LineWidth',lw(5));
hPins = plot(ax,[CSSSF(1,1),SSRF(1,1),RSF(1,1)],[CSSSF(1,2),SSRF(1,2),RSF(1,2)],'o','LineStyle','none','MarkerSize',pivotSize,'MarkerFaceColor',clr.Bg * 0,'MarkerEdgeColor',clr.White,'LineWidth',lw(5));
hAxle = plot(ax,AF(1,1),AF(1,2),'o','LineStyle','none','MarkerSize',(2 * 16 + 4) * pxPerMm * 0.75,'MarkerFaceColor',clr.Gold,'MarkerEdgeColor',clr.White,'LineWidth',lw(4));

% Handles and data the controls and update function need
H.Tyre = hTyre; H.Rim = hRim; H.Chainstay = hChainstay; H.Seatstay = hSeatstay;
H.Shock = hShock; H.Rocker = hRocker; H.Pins = hPins; H.Axle = hAxle; H.Trace = hTrace;
D.travelFrac = travelFrac; D.RSF = RSF; D.SSRF = SSRF; D.CSSSF = CSSSF; D.AF = AF;
D.RSTF = RSTF; D.SBBF = SBBF; D.CSBBF = CSBBF; D.r = r; D.rimR = rimR; D.circ = circ;


%% Controls (like the website)
px0 = figW + 24; % panel left edge
pw = panelW - 48; % panel content width
yc = figHt / 2; % controls centred vertically, like the website panel
uiText = @(str,pos,col,sz,wt,al) uicontrol(fig,'Style','text','String',str,'Position',pos, ...
    'BackgroundColor',clr.Black,'ForegroundColor',col,'FontName',fontName,'FontSize',sz, ...
    'FontWeight',wt,'HorizontalAlignment',al);

uiText("Rear suspension",[px0 yc+150 pw 26],clr.White,14,'bold','left');
uiText("Drag the slider to move the rear wheel through its travel. Suspension kinematics " + ...
    "are derived from custom built mathematics and physics models.",[px0 yc+66 pw 78],clr.Tyre,10,'normal','left');
uiText("Travel used",[px0 yc+30 pw/2 22],clr.Mute,10,'normal','left');
hPct = uiText("0%",[px0 + pw/2 yc+26 pw/2 30],clr.Gold,18,'bold','right');

hSlider = uicontrol(fig,'Style','slider','Min',0,'Max',1,'Value',restFrac, ...
    'SliderStep',[0.01 0.1],'Position',[px0 yc pw 20],'BackgroundColor',clr.Black);

btnW = (pw - 16) / 3;
uiBtn = @(str,x) uicontrol(fig,'Style','pushbutton','String',str,'Position',[x yc-52 btnW 36], ...
    'BackgroundColor',clr.Black,'ForegroundColor',clr.White,'FontName',fontName,'FontSize',11,'FontWeight','bold');
hMin = uiBtn("0%",px0);
hPlay = uiBtn("Pause",px0 + btnW + 8);
hMax = uiBtn("100%",px0 + 2 * (btnW + 8));

uiText(sprintf("Rests at sag (%.0f%%)  |  %.0f mm wheel travel", 100 * restFrac, wheelTravel(end)), ...
    [px0 yc-100 pw 20],clr.Mute,9,'normal','left');

% Shared state: mode = 'play' | 'idle' | 'tween'
st.mode = 'play'; st.t0 = tic; st.fr = restFrac;
st.tweenFrom = restFrac; st.tweenTo = restFrac; st.tweenT0 = tic;
setappdata(fig,'st',st);

addlistener(hSlider,'ContinuousValueChange',@(src,~) onSlider(fig,src.Value));
hSlider.Callback = @(src,~) onSlider(fig,src.Value);
hPlay.Callback = @(~,~) onPlay(fig);
hMin.Callback = @(~,~) onGoTo(fig,0);
hMax.Callback = @(~,~) onGoTo(fig,1);

% Website motion profile: fast hit, slower rebound, rest at sag
sCyc = @(t) mod(t, cycleTime); % time into the current cycle
travelProfile = @(t) restFrac + (peakTravel - restFrac) * ...
    max(0, min(sCyc(t) / compressTime, 1 - (sCyc(t) - compressTime) / reboundTime))^1.2;
tweenTime = 0.45; % [s] 0% / 100% button glide (website)


%% Save Video (videoCycles cycles, view only, before the controls go live)
% Rendered in its own plain figure (no buttons) and captured with print, not getframe,
% which crashes the MATLAB window renderer on Mac
if saveVideo
    nVideoFrames = round(videoCycles * cycleTime * fps);

    % Copy the bike view into a plain figure and map the moving handles onto the copy
    vidFig = figure('Color',clr.Bg,'Units','pixels','Position',[150 150 figW figH],'Resize','off', ...
        'MenuBar','none','ToolBar','none','NumberTitle','off','Name','Recording...', ...
        'InvertHardcopy','off');
    vidAx = copyobj(ax,vidFig);
    set(vidAx,'Units','pixels','Position',[1 1 figW figH]);
    srcKids = ax.Children;
    vidKids = vidAx.Children;
    HV = H;
    for fn = fieldnames(H)'
        HV.(fn{1}) = vidKids(srcKids == H.(fn{1}));
    end

    vid = VideoWriter(videoName,videoProfile);
    vid.FrameRate = fps;
    if strcmp(videoProfile,'MPEG-4'), vid.Quality = 95; end
    open(vid);
    cleanVid = onCleanup(@() close(vid)); % file is released even if something errors
    for k = 0:nVideoFrames - 1
        updateLinkage(HV,D,travelProfile(k / fps));
        drawnow;
        img = print(vidFig,'-RGBImage','-r0');
        if k == 0
            % MPEG-4 needs an even width and height that never changes
            vidH = 2 * floor(size(img,1) / 2);
            vidW = 2 * floor(size(img,2) / 2);
        end
        img = img(1:min(end,vidH), 1:min(end,vidW), :);
        img(end+1:vidH, :, :) = 0; % pad if a frame came back a pixel short
        img(:, end+1:vidW, :) = 0;
        writeVideo(vid,img);
        pause(0.01); % give the renderer a moment between captures
    end
    clear cleanVid % closes the file
    close(vidFig);
    fprintf('Saved %s (%d x %d, %d frames)\n', videoName, vidW, vidH, nVideoFrames);
    figure(fig);
    st.t0 = tic; setappdata(fig,'st',st);
end


%% Interactive Loop (runs until the figure is closed)
while ishghandle(fig)
    st = getappdata(fig,'st');
    switch st.mode
        case 'play'
            fr = travelProfile(toc(st.t0));
        case 'tween'
            kT = min(1, toc(st.tweenT0) / tweenTime);
            if kT < 0.5, e = 2 * kT^2; else, e = 1 - (-2 * kT + 2)^2 / 2; end
            fr = st.tweenFrom + (st.tweenTo - st.tweenFrom) * e;
            if kT >= 1, st.mode = 'idle'; end
        otherwise
            fr = st.fr;
    end
    st.fr = fr;
    setappdata(fig,'st',st);

    updateLinkage(H,D,fr);
    hSlider.Value = fr;
    hPct.String = sprintf('%d%%', round(100 * fr));
    if strcmp(st.mode,'play'), hPlay.String = "Pause"; else, hPlay.String = "Play"; end
    drawnow limitrate;
    pause(1 / fps);
end



%% Local Functions
function updateLinkage(H,D,fr)
RSk = interp1(D.travelFrac, D.RSF, fr);
SSRk = interp1(D.travelFrac, D.SSRF, fr);
CSSSk = interp1(D.travelFrac, D.CSSSF, fr);
Ak = interp1(D.travelFrac, D.AF, fr);
set(H.Tyre,'XData',Ak(1) + (D.r - 7) * cos(D.circ),'YData',Ak(2) + (D.r - 7) * sin(D.circ));
set(H.Rim,'XData',Ak(1) + D.rimR * cos(D.circ),'YData',Ak(2) + D.rimR * sin(D.circ));
set(H.Chainstay,'XData',[D.CSBBF(1),CSSSk(1)],'YData',[D.CSBBF(2),CSSSk(2)]);
set(H.Seatstay,'XData',[Ak(1),CSSSk(1),SSRk(1)],'YData',[Ak(2),CSSSk(2),SSRk(2)]);
set(H.Shock,'XData',[D.SBBF(1),RSk(1)],'YData',[D.SBBF(2),RSk(2)]);
set(H.Rocker,'XData',[D.RSTF(1),SSRk(1),RSk(1)],'YData',[D.RSTF(2),SSRk(2),RSk(2)]);
set(H.Pins,'XData',[CSSSk(1),SSRk(1),RSk(1)],'YData',[CSSSk(2),SSRk(2),RSk(2)]);
set(H.Axle,'XData',Ak(1),'YData',Ak(2));
idx = D.travelFrac <= fr;
set(H.Trace,'XData',[D.AF(idx,1); Ak(1)],'YData',[D.AF(idx,2); Ak(2)]);
end

function onSlider(fig,val)
% Dragging the slider stops playback and sets the travel directly
st = getappdata(fig,'st');
st.mode = 'idle';
st.fr = val;
setappdata(fig,'st',st);
end

function onPlay(fig)
% Play / pause toggle; play restarts the cycle from sag
st = getappdata(fig,'st');
if strcmp(st.mode,'play')
    st.mode = 'idle';
else
    st.mode = 'play';
    st.t0 = tic;
end
setappdata(fig,'st',st);
end

function onGoTo(fig,target)
% 0% / 100% buttons: stop and glide to full extension / full compression
st = getappdata(fig,'st');
st.mode = 'tween';
st.tweenFrom = st.fr;
st.tweenTo = target;
st.tweenT0 = tic;
setappdata(fig,'st',st);
end

function [P1,P2] = circleIntersect(C1,r1,C2,r2)
v = C2 - C1;
d = norm(v);
if d > r1 + r2 || d < abs(r1 - r2)
    P1 = [NaN NaN]; P2 = [NaN NaN];
    return;
end
a = (r1^2 - r2^2 + d^2) / (2 * d);
h = sqrt(r1^2 - a^2);
P0 = C1 + a * v / d;
nrm = [-v(2), v(1)] / d;
P1 = P0 + h * nrm;
P2 = P0 - h * nrm;
end