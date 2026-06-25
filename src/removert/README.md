# *Removert_ros2*
## How to use 
- First, compile the source 
```
$ mkdir -p ~/removert_ws/src
$ cd ~/removert_ws/src
$ git clone https://github.com/tx-lidar/removert_ros2.git
$ cd ..
$ colcon build --packages-select removert
$ source install/setup.bash
```
- Before starting the launch file, replace the dataset paths in `config/params_kitti.yaml` or `config/params_mulran_scliosam.yaml`. More details are shown in the tutorial video ([KITTI 09](https://youtu.be/V6OcdNVQRwg)).

- Then, you can start the *Removert*
```
$ ros2 launch removert run_kitti.launch.py # if you use KITTI dataset 
 or
$ ros2 launch removert run_scliosam.launch.py # see this tutorial: https://youtu.be/UiYYrPMcIRU
```

- (Optional) we supports Matlab tools to visulaize comparasions of original/cleaned maps (see tools/matlab).


## Further Improvements 
- We propose combining recent deep learning-based dynamic removal (e.g., [LiDAR-MOS](https://github.com/PRBonn/LiDAR-MOS)) and our method for better map cleaning 
    - Deep learning-based removal could run online and good for proactive removal of bunch of points. 
    - Removert currently runs offline but good at finer cleaning for the remained 3D points after LiDAR-MOS ran.     
- A [tutorial video](https://youtu.be/zWuoqtDofsE) and an example result for the KITTI 01 sequence: 
<p align="center"><img src="docs/fusion.png" width=550></p>

## Contact 
```
paulgkim@kaist.ac.kr
```

## Cite *Removert*
```
@INPROCEEDINGS { gskim-2020-iros,
    AUTHOR = { Giseop Kim and Ayoung Kim },
    TITLE = { Remove, then Revert: Static Point cloud Map Construction using Multiresolution Range Images },
    BOOKTITLE = { Proceedings of the IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS) },
    YEAR = { 2020 },
    MONTH = { Oct. },
    ADDRESS = { Las Vegas },
    NOTE = { Accepted. To appear. },
}
```

## License
 <a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-nc-sa/4.0/88x31.png" /></a><br />This work is supported by Naver Labs Corporation and by the National Research Foundation of Korea (NRF). This work is also licensed under a <a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/">Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License</a>.

## TODO (in order)
#### Near future 
- Full sequence cleaned-scan saver by automatically iterating batches (because using 50-100 scans for a single batch is recommended for computation speed)
- Adding revert steps (I think certainly removing dynamic points is generally more worthy for many applications, so reverting step is omitted currently)
- Automatically parse dynamic segments from the dynamic points in a scan (e.g., using DBSCAN on dynamic points in a scan)
- [x] Exmaples from MulRan dataset (for showing removert's availability for various LiDAR configurations) — see this [tutorial](https://youtu.be/UiYYrPMcIRU) 
- [x] (scan, pose) pair saver using SC-LeGO-LOAM or [SC-LIO-SAM](https://github.com/gisbi-kim/SC-LIO-SAM#applications), which includes a loop closing that can make a globally consistent map. — see this [tutorial](https://youtu.be/UiYYrPMcIRU)
- Examples from the arbitrary datasets using the above input data pair saver.
- Providing a SemanticKITTI (as a truth) evaluation tool (i.e., calculating the number of points of TP, FP, TN, and FN) 
- (Not certain now) Changing all floats to double

#### Future 
- Real-time LiDAR SLAM integration for better odometry robust to dynamic objects in urban sites (e.g., with LIO-SAM in the Riverside sequences of MulRan dataset)
- Multi-session (i.e., inter-session) change detection example
- Defining and measuring the quality of a static map
- Using the above measure, deciding when removing can be stopped with which resolution (generally 1-3 removings are empirically enough but for highly crowded environments such as urban roads) 
