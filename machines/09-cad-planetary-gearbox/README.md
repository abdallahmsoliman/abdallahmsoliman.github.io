# 5:1 planetary gearbox for a NEMA17 (CAD + FEA)

**Status:** CAD and analysis finished, not printed yet.

Module 1, teeth 18 / 27 / 72, fixed ring, carrier output, 623 and 6801 bearings.

![](results/gear_train.png)
![](results/exploded.png)
![](results/tooth_fea.png)

## Results

- No interference in the assembly or in six positions over one tooth pitch
- Tooth root stress at 0.4 N m: 9.0 MPa by FEA, 4.8 MPa by the Lewis equation (no stress concentration), safety factor 5 on 45 MPa
- About 185 g in PETG

## Run

```
python cad/gearbox.py
```

## Next steps on hardware

- [ ] Print one planet and the sun first to check backlash
- [ ] Measure output torque with a lever and a scale
