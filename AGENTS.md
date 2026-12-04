# Project working agreements

- The repository is boyoung666/V2X_Centralized_Mpc. The owner explicitly requested PUBLIC visibility on 2026-12-04. Keep that setting unless the owner requests another change. Do not add collaborators without instruction.
- Present the repository as an independent traffic-control research project. Keep the README, project overview, API documentation, evaluation protocol, validation record, and GitHub description in English. Do not include the removed course-assignment HTML.
- Keep code, SUMO inputs, reports, figures, and completed experiment evidence in this repository. Use Git commits and archive tags for history rather than sibling backup folders.
- After a coherent change, run relevant checks, commit, push to origin, and verify the remote state. The user has requested regular GitHub updates.
- Never commit server.local.json, environment files, passwords, tokens, or private keys. Review committed content before making anything public.
- Preserve raw experimental evidence and file fingerprints. Never describe historical or incomplete runs as results of the current algorithm.
- Experiments remain paused at the user's request. Do not start or resume simulations unless explicitly asked.
- Personal beginner learning notes under report/ remain in their original language. They are distinct from the English project-facing documentation. For PDF changes, update report/learning_report_content.py, rebuild with report/build_learning_report.py, and visually inspect changed pages.
- If GitHub CLI connections time out, reuse the currently enabled Windows system proxy for the CLI process when needed; do not change global network settings.
