# Navigation development

- Follow the approved Member B roadmap in docs/perception-estimation.md at the repository root. Work on the requested stage only.
- Keep sensor-processing code independent of ROS where practical. Use reproducible fixtures and independent analytic truth. Keep ground truth out of estimator inputs.
- Keep mocks out of production bringup. Coordinate shared topics, message schemas and transform ownership before adopting them.
- Coordinate with the owners before editing simulation, CAD, hardware, planning or control code.
- At the end of each approved implementation stage, review the diff, update progress and record actual tests and limitations. Commit only stage-related files and push to feature/perception-estimation. Report the hash and URL or the specific Git failure. Never force-push, merge or push to main as part of this workflow.
- Exclude build products, credentials, lab PDFs and large regenerable datasets.
- Use professional, neutral engineering language. Omit AI assistant and development tool branding from commit messages, source comments, project documentation, validation reports, generated figure titles and project filenames. Follow any separately applicable academic disclosure requirements.
