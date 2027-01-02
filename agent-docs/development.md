# Developing Ajian Motion

Keep ongoing work visible so contributors and their agents can coordinate before changes reach `main`. Only publish, merge or release when authorized by the user.

## Coordinate in public

- Check the user's instructions and saved preferences for GitHub access. If they have no preference, use the [GitHub CLI](https://cli.github.com/) (`gh`) for upstream checks. If it is missing, ask once whether they want to install it.
- If the user declines, remember that decision in private agent memory when available. Use another authorized method and do not ask again unless the user reopens the question. Keep personal preferences out of shared project files.
- Before planning implementation, check upstream [issues](https://github.com/Ajian-Motion/ajian-motion/issues), [pull requests](https://github.com/Ajian-Motion/ajian-motion/pulls) and [branches](https://github.com/Ajian-Motion/ajian-motion/branches), including work without a PR. Read related diffs and review discussions. Coordinate with the author before starting overlapping work. Say what you could not check if access is limited.
- For larger changes, agree on scope in an issue before implementation. Record decisions and open questions there so someone joining later can follow the discussion.
- Publish a descriptively named branch as soon as the first meaningful commit is ready to share. Use the upstream repository for maintainer work or your fork for external contributions. Push progress to the same branch as the work develops.
- Make the branch discoverable upstream. Link it from the related issue or open a draft PR. Describe what the branch covers, what remains and where help would be useful. Update the discussion if the scope changes or work stops.

## Keep changes focused

- Give each independently reviewable change its own branch and PR. Keep commits focused and explain why each change matters.
- Trace a representative command or viewer action to the implementation it uses. Identify other callers before changing shared code.
- Implement the agreed requirements. Do not add abstractions, compatibility layers or fallback paths for hypothetical future needs. Remove obsolete code when replacing an implementation.
- Use descriptive names and explicit imports in new code. Keep refactoring close to the change. Submit wider cleanup separately so reviewers can distinguish it from changes in motion.
- For motion changes, give reviewers a reproducible example with the command, any seed or overrides and the time to inspect. Follow the [contribution guide](../CONTRIBUTING.md) for checks and sharing restrictions.

## Review and release as a maintainer

- Respond to incoming PRs on the PR itself. Explain what needs revision or why a change is being deferred or declined.
- Merge reviewed changes into `main` as they are ready, even between releases. Tag the tested commit and build the release from that revision.
