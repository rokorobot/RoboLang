# Physical-run authorization 0.2

**Status:** decision [0047](decisions/0047-low-energy-bench-pilot.md) B6, delivery step 2. Reference:
`robolang.authorization`. **Physical mode is not enabled:** a chain that passes every check still ends in `A731`, a
`bench-low` cell included. Only 0047 delivery step 4, for one signed cell, may change that.

Everything is as in [authorization 0.1](authorization-v0.1.md), except the cell configuration, which may now be
version `"0.2"`. Task approvals and run grants stay version `"0.1"`; any other version is `A701`.

## Cell configuration 0.2

A cell configuration with `"version": "0.2"` has every field of 0.1 and exactly two more (both required; a missing or
malformed one is `A702`):

| Field | Form | Meaning |
|---|---|---|
| `energy_class` | `"bench-low"`, the only value in 0.2 | The cell is a low-energy bench inside every limit of 0047 section 3 |
| `measurement_sheet` | `{record, sha256}`: `record` printable ASCII (1–128 characters), `sha256` lowercase hex | The signed measurement sheet of the unit (0047 B8), part of the commissioning record. A new measurement (after any firmware or configuration change) means a new sheet, a new hash and a new cell configuration |

A version `"0.1"` cell with either field is `A702` (unknown field). A cell of any other version is `A701`.

## Checks

The order and codes of 0.1 are unchanged. `A731` ends every chain that passes them.
