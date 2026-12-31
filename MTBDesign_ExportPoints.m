%% Export Points - Unsagged, Build Points [mm]
% Point Names
pointName = ["BB"; "RearAxle"; "FrontAxle"; ...
    "HeadTubeTop"; "HeadTubeBottom"; "ForkCrown"; ...
    "SeatTubeTop"; "TopTubeAttachment"; "Saddle"; ...
    "StemClamp"; "Handlebar"; "Grip"; ...
    "MainPivot"; "HorstPivot"; "SeatstayRocker"; ...
    "RockerPivot"; "RockerShock"; "ShockFrame"];

% Point Coordinates
pointXY = [0, 0; AFrame; Fx0, Fy0; ...
    headTubeTopx, headTubeTopy; headTubeBotx, headTubeBoty; crownx, crowny; ...
    seatTubex, seatTubey; topTubeAttachmentx, topTubeAttachmenty; saddlex, saddley; ...
    stemClampx, stemClampy; handlex, handley; gripx, gripy; ...
    CSBBFrame; CSSSFrame; SSRFrame; ...
    RSTFrame; RSFrame; SBBFrame];

% Writing to CSV (z = 0, side view plane)
pointTable = table(pointName, pointXY(:,1), pointXY(:,2), zeros(size(pointXY,1),1), ...
    'VariableNames', ["Point","X_mm","Y_mm","Z_mm"]);
writetable(pointTable, "MTBDesign_Points.csv");
writematrix(pointXY, "MTBDesign_Points_XY.csv");

% Onshape Custom Feature (named variables + visible sketch points)
fid = fopen("MTBDesign_Points_Onshape.txt","w");
fprintf(fid,'annotation { "Feature Type Name" : "MTB Points" }\n');
fprintf(fid,'export const mtbPoints = defineFeature(function(context is Context, id is Id, definition is map)\n');
fprintf(fid,'    precondition\n    {\n');
fprintf(fid,'        annotation { "Name" : "Sketch plane", "Filter" : GeometryType.PLANE, "MaxNumberOfPicks" : 1 }\n');
fprintf(fid,'        definition.sketchPlane is Query;\n');
fprintf(fid,'    }\n    {\n');

% Named variables (#Point_x, #Point_y)
for i = 1:length(pointName)
    fprintf(fid,'        setVariable(context, "%s_x", %.3f * millimeter);\n', pointName(i), pointXY(i,1));
    fprintf(fid,'        setVariable(context, "%s_y", %.3f * millimeter);\n', pointName(i), pointXY(i,2));
end

% Sketch points on the chosen plane
fprintf(fid,'        var sketch = newSketchOnPlane(context, id + "points", { "sketchPlane" : evPlane(context, { "face" : definition.sketchPlane }) });\n');
for i = 1:length(pointName)
    fprintf(fid,'        skPoint(sketch, "%s", { "position" : vector(%.3f, %.3f) * millimeter });\n', ...
        pointName(i), pointXY(i,1), pointXY(i,2));
end
fprintf(fid,'        skSolve(sketch);\n');
fprintf(fid,'    });\n');
fclose(fid);