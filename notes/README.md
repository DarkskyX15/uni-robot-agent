English · [简体中文](README.zh-CN.md)

# Engineering notes

Use the same area names under `changes/` and `specs/`. Before designing or
editing a component, check the relevant specifications and recent changes.
Register new areas in both versions of this index and avoid duplicate names.

| Area | Scope |
|---|---|
| `dev-tooling` | Frontend development servers, integration testing and mock environments |
| `integrations` | Simulator and physical environment adapters, device interfaces, kinematics and environment service connections |

## Change records

Create one Markdown file per change under
`changes/<area>/<date>-<short-english-kebab-case-name>.md`. For example,
`changes/backend/2026-12-8-some-change.md`. Start with the purpose, changes and
affected workflows. Follow with a table of files relative to the repository
root. Include additions, edits, removals and both paths of any rename.

```markdown
# Change title

## Purpose and main changes

Describe the problem, implementation and impact.

## Files changed

| Repository path | Change |
|---|---|
| `relative/path` | Description |
```

## Specifications

Keep lasting design decisions in `specs/<area>/<component>.md`, for example
`specs/backend/account-system.md`. Describe responsibilities, design, interfaces,
data formats and maintenance constraints. Update specifications when the
corresponding design changes.
