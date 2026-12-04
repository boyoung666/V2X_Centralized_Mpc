# Project working agreements

- This project belongs in the owner's personal PRIVATE GitHub repository, boyoung666/v2x-centralized-mpc. Never publish it, add collaborators, or change visibility without explicit user instruction.
- Keep code, SUMO inputs, reports, figures and completed experiment evidence in this repository. Use Git commits and archive tags for history; do not create sibling backup folders or dated copies as a routine workflow.
- The user has requested regular GitHub updates. After completing a coherent change, run relevant checks, commit the changes and push to the configured private origin when authenticated. Never report a successful push without verification.
- Keep server.local.json, environment files, passwords, tokens and private keys out of all commits. Use the sample configuration and environment variables for server access.
- Preserve raw experiment evidence. Never replace incomplete runs or old-version results with claims about the current algorithm.
- Experiments are currently paused at the user's request. Do not start or resume simulations unless the user requests it.
- The main report is for a beginner learning MPC, not a teacher-facing submission or defense script. Update report/learning_report_content.py, rebuild with report/build_learning_report.py, and visually inspect the PDF when changing the learning report. It also updates report/大作业报告_第1组.md.

- If GitHub CLI connections time out, check the currently enabled Windows system proxy and use it for the CLI process if needed; do not change global network settings.
