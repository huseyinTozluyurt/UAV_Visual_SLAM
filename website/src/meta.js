// Details of the paper that appear in the title block and the citation.
export const paper = {
  title: 'From Sparse Visual SLAM to Dense Indoor Maps',
  subtitle: 'A Simulated Quadcopter Study with ORB-SLAM3 and Learned Map Enhancement',
  author: 'Hüseyin Tozluyurt',
  authorUrl: 'https://github.com/huseyinTozluyurt',
  date: '24 December 2026',
  codeUrl: 'https://github.com/huseyinTozluyurt/UAV_Visual_SLAM', // Address of the public code repository.
  siteUrl: 'https://huseyintozluyurt.github.io/UAV_Visual_SLAM/', // Address of the published site, used in the citation.
}

export const video = {
  id: 'ypmNvsta9NI', // The part of the YouTube address after youtu.be/
  title: 'ORB visual SLAM on the UAV, in ROS 2 with Gazebo and PX4',
}

export const bibtex = `@misc{tozluyurt2026indoor,
  author = {Tozluyurt, H{\\"u}seyin},
  title  = {From Sparse Visual {SLAM} to Dense Indoor Maps:
            A Simulated Quadcopter Study with {ORB-SLAM3}
            and Learned Map Enhancement},
  year   = {2026},
  month  = dec,${paper.siteUrl ? `\n  url    = {${paper.siteUrl}},` : ''}
  note   = {Project paper, not peer reviewed}
}`

export const sections = [
  ['introduction', 'Introduction'],
  ['system', 'Simulation platform'],
  ['mapping', 'Visual SLAM and mapping'],
  ['diagnostics', 'Diagnosis of the sparse map'],
  ['enhancement', 'Learned map enhancement'],
  ['results', 'Results'],
  ['limitations', 'Limitations'],
  ['conclusion', 'Conclusion and future work'],
]

// Figures, tables, equations and references are numbered by their position here,
// so keep them in the order in which they appear in the text.
export const figures = ['teaser', 'lab', 'rooms', 'architecture', 'stereo', 'topdown', 'map3d', 'kinematics',
  'heatmap', 'knn', 'dbscan', 'scattering', 'distance', 'motion', 'filter', 'scores', 'plan']
export const tables = ['platform', 'depth', 'slam', 'voxel', 'dbscan', 'filter', 'scores', 'parts']
export const equations = ['depth', 'deptherror', 'cov', 'eigen', 'surface', 'fscore']

const doi = (d) => `https://doi.org/${d}`
export const references = {
  orbslam3: ['C. Campos, R. Elvira, J. J. Gómez Rodríguez, J. M. M. Montiel, and J. D. Tardós', 'ORB-SLAM3: An accurate open-source library for visual, visual–inertial, and multimap SLAM', 'IEEE Transactions on Robotics, vol. 37, no. 6, pp. 1874–1890, 2021', doi('10.1109/TRO.2021.3075644')],
  ros2: ['S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall', 'Robot Operating System 2: Design, architecture, and uses in the wild', 'Science Robotics, vol. 7, no. 66, eabm6074, 2022', doi('10.1126/scirobotics.abm6074')],
  gazebo: ['N. Koenig and A. Howard', 'Design and use paradigms for Gazebo, an open-source multi-robot simulator', 'Proc. IEEE/RSJ IROS, pp. 2149–2154, 2004', doi('10.1109/IROS.2004.1389727')],
  px4: ['L. Meier, D. Honegger, and M. Pollefeys', 'PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms', 'Proc. IEEE ICRA, pp. 6235–6240, 2015', doi('10.1109/ICRA.2015.7140074')],
  sgm: ['H. Hirschmüller', 'Stereo processing by semiglobal matching and mutual information', 'IEEE Transactions on Pattern Analysis and Machine Intelligence, vol. 30, no. 2, pp. 328–341, 2008', doi('10.1109/TPAMI.2007.1166')],
  ransac: ['M. A. Fischler and R. C. Bolles', 'Random sample consensus: A paradigm for model fitting with applications to image analysis and automated cartography', 'Communications of the ACM, vol. 24, no. 6, pp. 381–395, 1981', doi('10.1145/358669.358692')],
  dbscan: ['M. Ester, H.-P. Kriegel, J. Sander, and X. Xu', 'A density-based algorithm for discovering clusters in large spatial databases with noise', 'Proc. KDD, pp. 226–231, 1996', null],
  forest: ['L. Breiman', 'Random forests', 'Machine Learning, vol. 45, no. 1, pp. 5–32, 2001', doi('10.1023/A:1010933404324')],
  sor: ['R. B. Rusu, Z. C. Marton, N. Blodow, M. Dolha, and M. Beetz', 'Towards 3D point cloud based object maps for household environments', 'Robotics and Autonomous Systems, vol. 56, no. 11, pp. 927–941, 2008', doi('10.1016/j.robot.2008.08.005')],
  lof: ['M. M. Breunig, H.-P. Kriegel, R. T. Ng, and J. Sander', 'LOF: Identifying density-based local outliers', 'Proc. ACM SIGMOD, pp. 93–104, 2000', doi('10.1145/342009.335388')],
  iforest: ['F. T. Liu, K. M. Ting, and Z.-H. Zhou', 'Isolation forest', 'Proc. IEEE ICDM, pp. 413–422, 2008', doi('10.1109/ICDM.2008.17')],
  bgk: ['K. Doherty, T. Shan, J. Wang, and B. Englot', 'Learning-aided 3-D occupancy mapping with Bayesian generalized kernel inference', 'IEEE Transactions on Robotics, vol. 35, no. 4, pp. 953–966, 2019', doi('10.1109/TRO.2019.2912487')],
  tanks: ['A. Knapitsch, J. Park, Q.-Y. Zhou, and V. Koltun', 'Tanks and Temples: Benchmarking large-scale scene reconstruction', 'ACM Transactions on Graphics, vol. 36, no. 4, art. 78, 2017', doi('10.1145/3072959.3073599')],
}
