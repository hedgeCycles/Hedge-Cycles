%% DEPRICATED - USE GITHUB APP

%% MTB DESIGN - Github Sync -----------------------------------------------
% Purpose:
% Sync files to github, whenever needed. Pick which files to commit.
% -------------------------------------------------------------------------

% Housekeeping
clc; clear; close all;

% Settings
msg  = 'latest results'; % User Input
user = "danwanthj";
tok  = getSecret("GITHUB_TOKEN");

% Choose Files
cd("/Users/danwanthj/Documents/GitHub/Hedge-Cycles");
repo = gitrepo;
candidates = [repo.ModifiedFiles; repo.UntrackedFiles];   % changed + new files
if isempty(candidates)
    disp("Nothing to commit.");
else
    shortNames = erase(candidates, repo.WorkingFolder + filesep);
    idx = listdlg('ListString', shortNames, 'SelectionMode', 'multiple', ...
        'PromptString', 'Files to commit:', 'ListSize', [400 300]);
    if isempty(idx)
        disp("No files selected.");
        return
    end
    files = candidates(idx);
    disp(shortNames(idx));
    add(repo, files);
    commit(repo, Files = files, Message = msg);
end

% Sync
leftover = repo.ModifiedFiles;   % changed files you didn't commit
if isempty(leftover)
    pull(repo, Username = user, Token = tok);
else
    warning("Skipping pull: uncommitted changes in %d file(s). Commit or move them to pull.", numel(leftover));
end
push(repo, Username = user, Token = tok);
disp("Successfully pushed to Github!");