# P3 data licence record — nuScenes

*Licence check first completed 2026-11-30; re-verified against the official
nuScenes pages on 2026-12-11. No account has been registered, no data has
been downloaded, and no extraction code has been started. The go / defer /
skip decision for P3 is still the project owner's.*

## Terms that apply

- The nuScenes dataset is free to use **strictly for non-commercial
  purposes** — personal, educational and some research use. Commercial use
  requires a separate licence from Motional.
  (https://www.nuscenes.org/nuscenes)
- Unless specifically labelled otherwise, the datasets are provided under
  **CC BY-NC-SA 4.0** with additional Dataset Terms; where the two conflict,
  the Dataset Terms prevail. Downloading or using the data counts as agreeing
  to both. Terms last updated 16 November 2021.
  (https://www.nuscenes.org/terms-of-use)
- Data derived from the datasets (tables, charts, metrics) is also subject
  to the Dataset Terms — so published P3 results must carry attribution and
  stay non-commercial, and share-alike applies to adaptations.
- Access is via an account on nuscenes.org and acceptance of the terms.
  Use the official site only, not third-party mirrors.

## Planned subset

- **mini split first**: 10 scenes (8 train / 2 val in the devkit split
  lists), intended for exploring the data before committing to trainval.
  Confirm the exact download size on the official download page at
  registration time; earlier secondary estimates put it around 10 GB.
- Full dataset (700 train / 150 val / 150 test scenes) is out of scope until
  the mini pipeline produces clean vs corrupted ADE/FDE numbers.

## Repository hygiene rules for P3

1. Never commit raw nuScenes data, frames, or derived frame extracts to this
   repository. Keep data outside the repo (gitignored path or external disk).
2. Any committed results file derived from nuScenes must note the dataset,
   the CC BY-NC-SA 4.0 + Dataset Terms basis, and the citation below.
3. Label the domain honestly: nuScenes is Boston/Singapore data; LatentDrive
   was trained on TIER IV Japan data. That mismatch is the distribution
   shift P3 exists to measure, not a defect to hide.
4. Extraction must bridge the known contract gap: nuScenes front frames are
   1600×900, the verified model contract is video `[B,3,4,256,512]` plus
   status `[B,16]` built from ego poses.

## Citation

```bibtex
@article{nuscenes2019,
  title={nuScenes: A multimodal dataset for autonomous driving},
  author={Caesar, Holger and Bankiti, Varun and Lang, Alex H and Vora, Sourabh
          and Liong, Venice Erin and Xu, Qiang and Krishnan, Anush and Pan, Yu
          and Baldan, Giancarlo and Beijbom, Oscar},
  journal={arXiv preprint arXiv:1903.11027},
  year={2019}
}
```

## Decision still needed

- **Go**: owner registers on nuscenes.org, accepts the terms, downloads the
  mini split; then the extraction pipeline (ROADMAP_P3 step 2) gets built.
- **Defer**: P3 stays parked; today's AFTER DARK unit goes to another open
  backlog item instead.
- **Skip**: close LATENTDRIVE issue #5 with this record as the reason.
