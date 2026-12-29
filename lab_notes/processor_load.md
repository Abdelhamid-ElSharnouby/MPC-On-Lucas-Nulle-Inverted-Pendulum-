# Laboratory notes: processor load readings

Compiled on 29 Dec 2026 from the working notes of the laboratory days
(30 Nov, 7, 9 and 10 Dec 2026). No value was added or changed.

The readings were taken by eye from the manufacturer's block "Processor load"
(CO3620-2A) while the program was running. They are not in the CSV exports.

## Readings

| Date | Program | Version | Model (.slx) | Reading | Condition noted |
|---|---|---|---|---|---|
| up to 30 Nov | L1/L2 | `campaign-1` | 9a7fb04 | about 8 % | not noted |
| up to 30 Nov | M2 | `campaign-1` | 9a7fb04 | about 8 % | not noted |
| up to 30 Nov | M3 | `campaign-1` | 9a7fb04 | about 1 % | at rest |
| up to 30 Nov | M3 | `campaign-1` | 9a7fb04 | about 10 % | balancing |
| 7 Dec | L2 | `campaign-1` | 9a7fb04 | 8 % | highest value seen |
| 7 Dec | M3 | `campaign-1` | 9a7fb04 | 10 % | highest value seen |
| 9 Dec | N1 | `campaign-2` | fd4f8d6 | 12 % | highest value seen |
| 9 Dec | M3 | `campaign-2` | fd4f8d6 | 11 % | highest value seen |
| 10 Dec | L2, without MPC and network | `cost-baseline` | d1340cf | 1 % | constant during swing-up and balancing |

The exact day of the first four readings was not noted. They were written down
in the summary of 30 Nov. The two readings of 9 Dec are also in `log.csv`
(N1 run 1 and M3 run 43).

A trial program with M3 and an earlier network showed 11 % on 7 Dec (model
4f7e4b3). It was a build test only and is not used in the thesis.

## What each program computes

- `campaign-1`: the MPC is computed in every program, also in L1 and L2, where
  it does not control the cart.
- `campaign-2`: the MPC and the network are computed in both N1 and M3.
- `cost-baseline`: the MPC and network blocks were removed by
  `tools/make_costbuild.m`. No control data were recorded with it.

## Limits

- The course material does not say whether the display shows an average or a
  maximum, or over which time.
- The display shows whole percentages only.
- There are one or two readings per program, taken on different days.
- The readings are not a measured computing time. No cost ratio between the
  controllers can be derived from them.
- The reason for the difference between L2 (8 %) and M3 (10 %) in `campaign-1`
  was not tested. Both programs compute an MPC.
