# Integrated P4: bounded failure diagnosis, all11 recorded streams

No new actor, inference, scene, parameter or control rule was run. The rejected
RC remains rejected. The immutable source/output stage is d012697c; its independent
negative-result signoff is105ca5c2. Active statistical source is analyze_rev03.py,
presealed6ba1638b. Initial revisions remain unrun and intact.14 pure tests pass.

## What is excluded, and what remains open

- Across9,900 positive exposures,23,262 original/proposed init-table entries were
  compared to the same-exposure current PoseEstimator. Success identity matches in
  all cases;23,242 successful p/q pairs are IEEE identical. Every cached normal
  pitch flag isfalse, consistent with the loaded normal-board PoseEstimator setting.
  Different default normal-pitch flags do not explain this archive's degradation.
  This does not exclude effects of changed PnP geometry at initialization.
- There are88 actual RC init-cache calls. The only used non-legacy-ranked PnP branch
  is a genre1 object in02 combined at6.725s exposure. No actual genre4 init used an
  additional branch switch caused by the P4 ranking layer. Branch numbering across
  changed input corners is not a certified physical identity, and earlier changed
  initialization geometry can still affect later priors.
- All5 actual-selection transition groups are retained:11 first,3697 O→O,
  1774 O→P,1772 P→O,2646 P→P. Some original selections have no corrected target
  state, and this missingness is explicitly counted. All original selections in
  these runs have the frontend reason no_change, rather than a rejected PnP
  transaction. Detailed P1 per-object rejection reasons were not emitted; one
  cannot distinguish their causes from this logger alone.
- The refined frames are materially different measurements: aggregate point
  displacement means2.800px on O→P and2.374px on P→P; corresponding mean lightbar
  height changes are+13.565% and+10.903%. These are within-frame original/proposed
  comparisons. They are not temporal physical-board matches or calibrated noise.
- A universal claim that switching itself causes worse omega is not supported.
  Effects differ by stream and persist on both O→O and P→P. For06 combined, mean
  squared omega-error excess on matched O→O frames is5.155(rad/s)^2, with5.139
  already present in the incoming prior. On P→P the excess is1.905, including
  a0.777 increase through that update. These conditional descriptive differences
  do not share a common prior and therefore are not a causal ablation.

## A specific structural event, without a tuned threshold

CHRONOLOGY enumerates all11 streams using the exact predicate: both versions have
an actual correction, RC uses unchanged original observations, and accepted-bar
cardinality differs. There is exactly one such event:06 combined, exposure13.8625s,
control13.87s. T2 accepts4 bars and changes omega5.9961→3.1839rad/s; RC accepts3
and changes6.4193→9.2588rad/s. Thus identical current original measurements produce
opposite-sign corrections under different pre-existing model states/associations.
Internal board/bar labels are not ground-truth board identities.

The immediately preceding actual refinement is exposure13.8375s/control13.84s:
1.548px point displacement and+5.798% mean bar-height change. Its T2 omega update is
−0.20756rad/s, RC is+0.55069rad/s; their priors already differ. The full current
records establish a targeted hypothesis to test, but cannot prove whether that
refinement, older state history, or association selection caused the next failure.
A same-prior original/refined intervention is needed for that attribution. No new
candidate or intervention has been run here.

## Recovery wording correction; original gate unchanged

The registered first-correct-sign recovery test remains failed. In development03,
19.5s yields T2 omega−0.01213 and RC+0.00635rad/s. At19.525s both again have the
wrong positive sign. Both become substantially negative at19.8s. The registered
+300ms difference must not be described as a300ms delay in stable recovery. We do
not replace the original gate with a post-hoc sustained-sign gate.

The06 old first-sign difference is also nearzero at15.2s (T2+0.000836,
RC−0.06723rad/s), then both have the correct positive sign at15.225s.06 combined
has a larger state difference at14.0s (T2−0.41496,RC+1.21979rad/s). All three
complete reversal-to-next-reversal intervals are preserved as51/52/51-row CSVs.
None contains a genre4 authoritative initialization. Missing corrected-state rows
remain blank, not zero. All original tracking=true control opportunities remain
available, so full4 output-shape gaps are not classified as loss of tracking.

## Limitations and reproduction

No exact per-bar innovation/K was logged in this actor; an observed delta omega
cannot be decomposed into those terms from these records. Pooled strata are
confounded by visibility, motion, prior-state history and correction missingness.
GT only supplies offline angular-rate error at the exact recorded exposure.

With the entire original private workspace, active analysis is
python analyze_rev03.py. It rejects existing outputs. PRE_RUN_SEAL_REV03 locks
10,665 dependencies. The complete RC/R0 archives and source/config inputs are
external dependencies, not included as a standalone public reproduction. No Git
publication was attempted. New work must use a separately frozen output directory.
