# Bike-Physics-Model

## Committing to Github
1. Use MTBDesign_GitSync.m
2. If needed add file with unique name to "Files" section
3. Update the second item to unique name in add() function
4. Update msg with your message
5. Update "Files=" item to unique name in commit() function
6. Run the code to commit your changes

## Troubleshooting

### "The remote is ahead of your local branch"

Running `MTBDesign_GitSync` can fail with:

```diff
- Unable to push to the remote "origin" at https://github.com/hedgeCycles/Hedge-Cycles.git.
- Error in matlab.git.GitRepository/push
- Error in MTBDesign_GitSync (line 41)
-     push(repo, Username = user, Token = tok);
- Caused by:
-     The remote is ahead of your local branch. Pull from the remote and then retry.
```

This happens when someone else pushed to `main` after your last pull. To fix it, run this in Terminal (macOS) or PowerShell (Windows):

```bash
cd path/to/Hedge-Cycles
git pull --no-rebase --no-edit origin main
```

Then run `MTBDesign_GitSync` again.
