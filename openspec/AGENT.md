--- Page 1 ---
# OpenSpec Instructions

Instructions for AI coding assistants using OpenSpec in this monorepo.

## Naming Conventions

OpenSpec CLI requires flat directories under `openspec/specs/` and `openspec/changes/`. To keep things organized in a large monorepo, we use **structured naming conventions** instead of nested folders.

### Spec Naming

`{scope}-{module}[-{feature}]`

> **Note:** The OpenSpec CLI does not support underscores (`_`) as separators — always use hyphens (`-`).

- **scope**: identifies which project or domain owns this spec (see [Allowed Scopes](#allowed-scopes))
- **module**: the functional area within that scope
- **feature** (optional): a specific feature within the module

### Change Naming

`{verb}-{scope}-{module}[-{feature}]`

- **verb**: what kind of change this is (see [Allowed Verbs](#allowed-verbs))
- Remaining segments follow the same pattern as spec naming

