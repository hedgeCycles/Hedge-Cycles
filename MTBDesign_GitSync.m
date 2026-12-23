%% MTB DESIGN - Github Sync ----------------------------------------------- 
% Purpose: 
% Sync files to github, whenever needed.
% -------------------------------------------------------------------------


%% Houskeeping
% Clean up workspace
clc; clear; close all;


%% Settings
msg  = 'extra display function added';
user = "danwanthj";
tok  = getSecret("GITHUB_TOKEN");


%% Sync
cd("/Users/danwanthj/Documents/GitHub/Hedge-Cycles");
repo = gitrepo;

changed = repo.ModifiedFiles;
disp(changed)
if ~isempty(changed)
    disp(changed)
    add(repo, changed)
    commit(repo, Message = msg)
end

pull(repo, Username = user, Token = tok); % 2. bring in teammates' commits
push(repo, Username = user, Token = tok); % 3. send yours
disp("Successfully pushed to Github!");