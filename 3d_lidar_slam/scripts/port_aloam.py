"""Generate the ROS 2/Ouster adaptation; never modify the pinned upstream checkout."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[4]


def generate(output=None, source=None):
    output = Path(output) if output else ROOT / 'build/3d_lidar_slam/ported'
    source = Path(source) if source else ROOT / 'src/3d_lidar_slam/A-LOAM'
    output.mkdir(parents=True, exist_ok=True)
    for name in ['scanRegistration', 'laserOdometry', 'laserMapping']:
        text = (source / f'src/{name}.cpp').read_text()
        text = re.sub(r'#include <(?:ros/ros|sensor_msgs/\w+|nav_msgs/\w+|geometry_msgs/\w+|tf/[\w_]+)\.h>', '', text)
        text = '#include "ros2_compat.hpp"\n' + text
        text = text.replace('<opencv/cv.h>', '<opencv2/core.hpp>')
        text = re.sub(r'(\w+(?:\.front\(\))?->header\.stamp)\.toSec\(\)', r'lab::seconds(\1)', text)
        text = text.replace('ros::Time().fromSec(', 'lab::stamp(')
        text = text.replace('return 0;', 'lab::cleanup();\n    return 0;')
        for frame in ['camera_init', 'aft_mapped', 'camera', 'laser_odom']:
            text = text.replace(f'"/{frame}"', f'"{frame}"')
        if name == 'scanRegistration':
            text = text.replace('pcl::PointCloud<pcl::PointXYZ> laserCloudIn;', 'pcl::PointCloud<pcl::PointXYZI> laserCloudIn;')
            text = text.replace('pcl::fromROSMsg(*laserCloudMsg, laserCloudIn);', '''
    // Native ring IDs, NOT the Velodyne elevation formula: Ouster OS1-32 uses
    // a different vertical FOV/order. The simulated scan is instantaneous.
    sensor_msgs::PointCloud2ConstIterator<float> px(*laserCloudMsg, "x"), py(*laserCloudMsg, "y"), pz(*laserCloudMsg, "z");
    sensor_msgs::PointCloud2ConstIterator<uint16_t> ring(*laserCloudMsg, "ring");
    for (; px != px.end(); ++px, ++py, ++pz, ++ring) {
        pcl::PointXYZI p; p.x=*px; p.y=*py; p.z=*pz; p.intensity=*ring;
        laserCloudIn.push_back(p);
    }
    if (laserCloudIn.size() < 20 || laserCloudIn.size() >= 400000) return;
''')
            begin = text.index('        float angle = atan(')
            end = text.index('        laserCloudScans[scanID].push_back(point);', begin)
            text = text[:begin] + '''        int scanID = static_cast<int>(laserCloudIn.points[i].intensity);
        if (scanID < 0 || scanID >= N_SCANS) { --count; continue; }
        point.intensity = static_cast<float>(scanID);
''' + text[end:]
            text = text.replace('nh.param<int>("scan_line", N_SCANS, 16)', 'nh.param<int>("scan_line", N_SCANS, 32)')
            text = text.replace('header.frame_id = "camera_init"', 'header.frame_id = "aft_mapped"')
            begin=text.index('    int cloudSize = laserCloudIn.points.size();')
            end=text.index('    int count = cloudSize;',begin)
            text=text[:begin]+'''    int cloudSize = laserCloudIn.points.size();
    if (cloudSize < 20) return;
'''+text[end:]
        if name == 'laserOdometry':
            text = text.replace('header.frame_id = "camera"', 'header.frame_id = "aft_mapped"')
            text = text.replace('''printf("unsync messeage!");
                ROS_BREAK();''', '''// ROS 2 topics may discover independently; discard older incomplete groups.
                double newest = std::max({timeCornerPointsSharp,timeCornerPointsLessSharp,
                    timeSurfPointsFlat,timeSurfPointsLessFlat,timeLaserCloudFullRes});
                if (timeCornerPointsSharp < newest) cornerSharpBuf.pop();
                if (timeCornerPointsLessSharp < newest) cornerLessSharpBuf.pop();
                if (timeSurfPointsFlat < newest) surfFlatBuf.pop();
                if (timeSurfPointsLessFlat < newest) surfLessFlatBuf.pop();
                if (timeLaserCloudFullRes < newest) fullPointsBuf.pop();
                rate.sleep();
                continue;''')
        if name == 'laserMapping':
            text = text.replace('while(1)', 'while(ros::ok())')
            # Inspect queues under their mutex, then release it before Ceres.
            old = '''while (!cornerLastBuf.empty() && !surfLastBuf.empty() &&
\t\t\t!fullResBuf.empty() && !odometryBuf.empty())
\t\t{
\t\t\tmBuf.lock();'''
            new = '''while (ros::ok())
        {
            mBuf.lock();
            if (cornerLastBuf.empty() || surfLastBuf.empty() || fullResBuf.empty() || odometryBuf.empty()) {
                mBuf.unlock(); break;
            }'''
            if old not in text:
                raise RuntimeError('upstream mapping queue structure changed')
            text = text.replace(old, new)
            text = text.replace('printf("unsync messeage!");\n\t\t\t\tmBuf.unlock();\n\t\t\t\tbreak;', '''double newest = std::max({timeLaserCloudCornerLast,timeLaserCloudSurfLast,
                    timeLaserCloudFullRes,timeLaserOdometry});
                if (timeLaserCloudCornerLast < newest) cornerLastBuf.pop();
                if (timeLaserCloudSurfLast < newest) surfLastBuf.pop();
                if (timeLaserCloudFullRes < newest) fullResBuf.pop();
                if (timeLaserOdometry < newest) odometryBuf.pop();
                mBuf.unlock();
                continue;''')
            text = text.replace('ros::spin();\n\n\tlab::cleanup();', 'ros::spin();\n    mapping_process.join();\n\tlab::cleanup();')
            text = text.replace('std::mutex mBuf;', 'std::mutex mBuf;\nstd::mutex poseMutex;')
            text = text.replace('void transformUpdate()\n{', 'void transformUpdate()\n{\n    std::lock_guard<std::mutex> guard(poseMutex);')
            text = text.replace('// high frequence publish', '// high frequence publish\n    std::lock_guard<std::mutex> guard(poseMutex);')
        (output / f'{name}.cpp').write_text(text)
    return output


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--source', type=Path)
    args = parser.parse_args()
    print(generate(args.output, args.source))
