# Bike-Physics-Model

## Committing to Github
1. Use MTBDesign_GitSync.m
2. If needed add file with unique name to "Files" section
3. Update the second item to unique name in add() function
4. Update msg with your message
5. Update "Files=" item to unique name in commit() function
6. Run the code to commit your changes

## Troubleshooting
A common error occurs: 
$\color{red}{\text{Unable to push to the remote "origin" at https://github.com/hedgeCycles/Hedge-Cycles.git.}}$

$\color{red}{\text{Error in matlab.git.GitRepository/push}}$

$\color{red}{\text{Error in MTBDesign_GitSync (line 41)}}$$
$\color{red}{\text{push(repo, Username = user, Token = tok);}}$
$\color{red}{\text{^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^}}$
$\color{red}{\text{Caused by:}}$
    $\color{red}{\text{The remote is ahead of your local branch. Pull from the remote and then retry.}}$

To fix this issue run in Terminal or Windows Powershell:
$\color{blue}{\text{cd}}$ $\color{green}{\textsf{path/to/Hedge-Cycles}}$
$\color{blue}{\text{git}}$ $\color{green}{\textsf{pull --no-rebase --no-edit origin main}}$
