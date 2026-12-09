# Alex’s December 8 protoboard recordings

All four files decoded with a 16-byte NW header, 12,288-byte SD blocks, 120-byte frames and a declared rate of 225 Hz. Percentages count frames with the slot’s fresh-data bit set. Times are relative to each file’s first frame.

| Take | Seconds | Frames | Non-prosthetic thigh / calf | Prosthetic thigh / calf | All four fresh | Longest frame interval |
|---|---:|---:|---:|---:|---:|---:|
| 14 | 69.477 | 15,402 | 96.03% / 96.59% | 99.83% / 99.91% | 95.72% | 211.8 ms |
| 15 | 19.031 | 4,284 | 96.01% / 20.35% | 99.81% / 99.81% | 20.28% | 4.5 ms |
| 16 | 19.238 | 4,284 | 96.73% / 96.62% | 99.95% / 99.93% | 96.24% | 211.0 ms |
| 17 | 6.998 | 1,530 | 99.87% / 99.80% | 99.80% / 99.93% | 99.67% | 210.6 ms |

## Where the signal drops

- **15.LEG** begins with four fresh IMUs. From 4.041 s through the final frame at 19.031 s, slot 1 (non-prosthetic calf, A4/A5, 0x68) has zero fresh samples in 3,374 consecutive frames. Its thigh partner (0x69) reports fresh data in 3,242 of those frames. The sequence and frame timing remain regular across the outage.
- **14.LEG and 16.LEG** contain 499 and 127 frames respectively where both A4/A5 slots miss together. Some runs last around a tenth of a second. Inspect the common part of the wiring as well as the calf link. The recorded mask cannot separate a bus error from a successful poll with no new data.
- **14, 16 and 17** contain five, one and one roughly 210–212 ms gaps between frame starts, respectively. All four files have increasing timestamps and contiguous sequence numbers. Sequence increments per acquired frame, so it cannot expose acquisition time lost between frames. These gaps affect every channel.
- Software orientation is marked available wherever a slot is fresh. The decoder found zero out-of-bounds quaternion vector norms, and one raw IMU axis rail hit (slot 0 in file 14). These checks do not establish anatomical orientation or class labels.

## Classifier use

Keep the raw takes. Exclude the tail of 15 starting at 4.041 s from four-sensor training and split takes at the long time gaps. As a strict baseline, the longest contiguous segments with all four slots fresh and no step above 5 ms are 277, 410, 384 and 544 frames in files 14–17, respectively. Each file therefore contains at least one candidate 225-frame input. Use only windows with verified movement labels. Looser acceptance of isolated missing samples requires the same validity-mask policy in training and live inference.

## Bench isolation

On a USB-monitored reset of the original protoboard firmware, the SD partition was readable and 17.LEG was the highest file. Slots 0, 1 and 3 initialized on their first attempt. Slot 2 (prosthetic thigh) received an address NACK on its first attempt, then initialized on its second. All four reached Ready. The 7-segment display on I2C0 failed setup on this boot, so its visible digits could not confirm switch activity. Serial independently confirmed both the start and the successful close of the stationary bench take 18.LEG.

18.LEG decoded directly from the card. In 3.362 s it captured 758 frames, including 756 with all four slots fresh. The slot counts were 757, 757, 758 and 757. The longest frame interval was 4.494 ms. The four stationary median acceleration magnitudes ranged from 0.992 to 1.018 g and each slot’s six raw axes varied over the take. This establishes a short healthy stationary baseline with the same harness.

After flashing the updated recorder, all four slots initialized on their first attempt. During 19.LEG Tim moved the non-prosthetic thigh-to-calf cable, with possible slight movement of the calf module. Serial confirmed file start and close, and the display showed 0019. The updated counters reported zero I2C errors on all four slots. Successful polls without new data numbered 1, 3, 2 and 1 respectively. This cable-motion test did not reproduce the outage.

Run a short worn walking take with the same harness and check it before collecting a full session. If the calf outage recurs, substitute a known-good cable on that link with power off and repeat on the same controller. If the fault persists, swap the two 0x68 lower modules with power off, leaving cables in position. A fault moving from slot 1 to slot 3 implicates the module. A fault staying on slot 1 points toward that wiring or bus. Record the swapped positions and restore them before collecting labeled movement. Testing the same harness on the custom PCB is a separate comparison.
