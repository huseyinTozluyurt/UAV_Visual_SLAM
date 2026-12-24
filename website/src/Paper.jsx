import { useEffect, useState } from 'react'
import Architecture from './Architecture.jsx'
import { bibtex, paper, references, sections } from './meta.js'
import { Cite, Eq, Fig, Img, M, Ref, Section, Table } from './parts.jsx'

function Contents() {
  const [current, setCurrent] = useState('')
  useEffect(() => {
    const observer = new IntersectionObserver((entries) => {
      const entry = entries.find((e) => e.isIntersecting)
      if (entry) setCurrent(entry.target.id)
    }, { rootMargin: '-15% 0px -80% 0px' })
    sections.forEach(([id]) => observer.observe(document.getElementById(id)))
    return () => observer.disconnect()
  }, [])
  return (
    <nav className="contents" aria-label="Contents">
      <h2>Contents</h2>
      <ol>
        {sections.map(([id, title], i) => (
          <li key={id}>
            <a href={`#${id}`} aria-current={current === id ? 'true' : undefined}><span>{i + 1}</span>{title}</a>
          </li>
        ))}
        <li><a href="#references"><span />References</a></li>
      </ol>
    </nav>
  )
}

function CopyCitation() {
  const [label, setLabel] = useState('Copy BibTeX')
  const copy = () => navigator.clipboard.writeText(bibtex)
    .then(() => setLabel('Copied'), () => setLabel('Select the text above to copy it'))
  return <button type="button" className="copy" onClick={copy} aria-live="polite">{label}</button>
}

export default function Paper() {
  return (
    <div className="page">
      <header>
        <h1>{paper.title}</h1>
        <p className="subtitle">{paper.subtitle}</p>
        <p className="byline"><a href={paper.authorUrl}>{paper.author}</a></p>
        <p className="byline">
          {paper.date}. Project paper, not peer reviewed.
          {paper.codeUrl && <> <a href={paper.codeUrl}>Source code</a></>}
        </p>
        <div className="abstract">
          <h2>Abstract</h2>
          <p>
            Feature-based visual SLAM gives accurate but sparse maps: points lie on corners and textures, while the walls
            and floors between them stay empty. This paper describes a simulation in which a quadcopter with a
            stereo camera maps a furnished five-room laboratory, and a method that turns the resulting ORB-SLAM3 map into
            closed surfaces. A random forest first removes points that are likely to be wrong. Planes are then extracted, and
            kernel inference with lines of sight fills them while leaving doorways open. On a map of 14,637 points, scored
            against the known geometry of the simulated building with a tolerance of 10 cm, coverage of the visible surfaces
            rises from 19.5% to 85.5%, and the share of points that lie on a real surface rises from 93.2% to 99.2%.
          </p>
          <p>
            About 72% of the reconstructed surface cells are inferred, not measured, and only 48% of the furniture is covered.
            An ablation shows that the plane model, not the learned filter, provides the gain in coverage. All results come
            from simulation.
          </p>
        </div>
      </header>

      <Contents />

      <main>
        <Fig id="teaser" wide caption={<>
          The same map before and after enhancement. <b>Left:</b> the sparse ORB-SLAM3 map. <b>Right:</b> the enhanced map
          with floor (grey), walls (blue) and objects (orange). The ceiling is left out so that the rooms are visible.
        </>}>
          <Img src="enhanced-3d.png" width={1418} height={607} alt="Two 3D views of the laboratory: scattered grey SLAM points on the left, closed blue walls and a grey floor on the right" />
        </Fig>

        <Section id="introduction">
          <p>
            A small aerial robot that flies indoors cannot rely on satellite positioning. It has to find its position from its
            own sensors and build a map while it moves. Visual SLAM systems such as ORB-SLAM3 <Cite of="orbslam3" /> do this
            with cameras alone, and they estimate the trajectory precisely. Their maps, however, are made for localisation.
            They hold the points that were useful for tracking, not the surfaces a planner or a person would want to see.
          </p>
          <p>
            Two questions follow. How good is such a map as a description of a building? And how much of the missing surface
            can be recovered from the sparse points and the flight path alone? Both need exact ground truth, which is hard to
            obtain in a real building. This work therefore uses a simulated laboratory whose geometry is known, built with
            ROS 2 <Cite of="ros2" />, Gazebo <Cite of="gazebo" /> and the PX4 flight controller <Cite of="px4" />.
          </p>
          <p>The contributions are:</p>
          <ul>
            <li>a modular simulation of an indoor laboratory with a physically simulated quadcopter, a synchronised stereo
              camera and an IMU (<Ref sec="system" />);</li>
            <li>a mapping pipeline that flies a route through every room and saves the ORB-SLAM3 map
              (<Ref sec="mapping" />);</li>
            <li>a quantitative diagnosis of the sparse map, covering density, connectivity, local geometry and the influence
              of the UAV’s motion (<Ref sec="diagnostics" />);</li>
            <li>a map enhancement method that combines a learned point filter with plane-based surface inference, with an
              ablation and a score for each kind of surface (<Ref sec="enhancement" /> and <Ref sec="results" />).</li>
          </ul>
        </Section>

        <Section id="system">
          <h3>Laboratory</h3>
          <p>
            The laboratory consists of a main lab, a north and an east corridor, an office and a storage room
            (<Ref fig="lab" />). The floor area is about 240 m² and the ceiling height is 3.2 m. The main lab and the two
            corridors form a loop, so that loop closure can be tested. The layout offers both good and difficult conditions for visual
            SLAM: wall finishes range from brick to plain plaster, lighting ranges from bright to dim, and each poster design
            appears twice to provoke false place recognition (<Ref fig="rooms" />).
          </p>
          <Fig id="lab" wide caption="The laboratory in Gazebo, seen from the south with the ceiling hidden, and the quadcopter on its landing pad, before the stereo camera was mounted.">
            <div className="pair">
              <Img src="lab-overview.jpg" width={920} height={450} alt="Cutaway view of the five furnished rooms of the simulated laboratory" />
              <Img src="uav.jpg" width={1000} height={700} alt="Simulated quadcopter standing on a landing pad marked with an H" />
            </div>
          </Fig>
          <Fig id="rooms" caption="Rendered views of the main lab, the corridors and the office. Surfaces and lighting differ between the rooms.">
            <Img src="lab-views.jpg" width={1600} height={1203} alt="Nine interior views showing brick, plaster and wood walls, furniture, doors, ducts and corridors" />
          </Fig>

          <h3>Quadcopter and flight control</h3>
          <p>
            The UAV is a 2.0 kg quadcopter whose motion results from simulated rotor forces. PX4 runs in
            software-in-the-loop mode and exchanges sensor data and motor speeds with Gazebo directly. A single ROS 2 node
            turns takeoff, position, velocity and landing commands into PX4 setpoints, so no other node can compete with the
            flight controller. PX4 flies on the exact simulated position. SLAM runs beside it and is compared with it, which
            means that a tracking failure cannot crash the UAV. <Ref tab="platform" /> lists the main parameters
            and <Ref fig="architecture" /> shows the data flow.
          </p>
          <Table id="platform" text={2} caption="Main parameters of the platform." head={['Component', 'Configuration']} rows={[
            ['Software', 'Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.18.0'],
            ['Airframe', '2.0 kg, 0.60 m over the propellers, thrust-to-weight ratio 1.74'],
            ['Flight limits', '0.8 m/s horizontal, 0.5 m/s vertical, 0.8 rad/s yaw'],
            ['Stereo camera', '2 × RGB, 640 × 480 at 30 Hz, 90° horizontal field of view, 0.12 m baseline'],
            ['IMU', '250 Hz, with the noise of a MEMS sensor'],
            ['Laboratory', '5 rooms, about 240 m², 100 placed models of 35 types'],
          ]} />
          <Fig id="architecture" caption="Data flow. The upper two rows run during the flight. The bottom row works offline on the saved map.">
            <Architecture />
          </Fig>

          <h3>Stereo camera and depth</h3>
          <p>
            Both cameras share one parameter file, so images, calibration and coordinate frames always agree. Left and right
            images carry identical timestamps (<Ref fig="stereo" />). With focal length <M>{'f = 320'}</M> px and
            baseline <M>{'B = 0.12'}</M> m, a disparity <M>d</M> corresponds to the depth
          </p>
          <Eq id="depth">{'Z = \\frac{fB}{d} = \\frac{38.4\\ \\mathrm{px\\,m}}{d}.'}</Eq>
          <p>An error in disparity therefore grows with the square of the distance:</p>
          <Eq id="deptherror">{'\\delta Z \\approx \\frac{Z^2}{fB}\\,\\delta d.'}</Eq>
          <Fig id="stereo" caption="Left and right image of the stereo camera, taken on the landing pad.">
            <Img src="stereo-pair.jpg" width={1280} height={480} alt="Two nearly identical camera images of the main lab with a desk, server racks and an open door" />
          </Fig>
          <p>
            An optional node computes dense depth with semi-global matching <Cite of="sgm" />. Its measured error follows{' '}
            <Ref eq="deptherror" /> in shape, as <Ref tab="depth" /> shows. The maps in this paper do not use dense depth. They are built
            from the features that ORB-SLAM3 matches itself.
          </p>
          <Table id="depth" caption="Typical error of dense stereo depth against true depth, on a tour through all rooms. About 89% of the image receives a depth value." head={['Distance', 'Typical error']} rows={[
            ['up to 2 m', '1 cm'], ['2 to 4 m', '3 cm'], ['4 to 7 m', '10 cm'], ['7 to 10 m', '28 cm'],
          ]} />
        </Section>

        <Section id="mapping">
          <p>
            ORB-SLAM3 runs in stereo mode as a ROS 2 node. It publishes the pose for every tracked image and the correction
            from <code>map</code> to <code>odom</code>. The number of features was reduced to 800 per image and the image
            pyramid to 4 levels. On a recorded tour, the default 1,200 features and 8 levels gave several times the error,
            mostly while the UAV turned on the spot.
          </p>
          <p>
            For a mapping flight, the UAV takes off, visits every room, returns to the landing pad and lands. Recognising the
            start closes the loop and corrects the drift that has built up. The map is then saved as a point cloud together
            with the corrected keyframe trajectory.
          </p>
          <Table id="slam" caption="Position error (RMS) of ORB-SLAM3 at 640 × 480, against the simulator’s ground truth. Measured on a computer without a graphics card." head={['Run', 'Live pose', 'Finished map']} rows={[
            ['New flight through all rooms', '14 cm', '3 cm'],
            ['Recorded tour, several runs', '3 to 6 cm', '3 to 10 cm'],
          ]} />
          <p>
            <Ref tab="slam" /> gives the accuracy. Tracking was never lost in these runs. The live pose on a new flight was up to
            30 cm off and missed the project’s target of 10 cm. The finished map is better than the live pose because loop closure corrects
            the whole trajectory afterwards. Results vary between runs, since ORB-SLAM3 works in parallel threads.
          </p>
          <p>
            The rest of this paper analyses one map, recorded on 23 December 2026. It holds 14,637 points and 259 keyframes
            (<Ref fig="topdown" /> and <Ref fig="map3d" />). The flight lasted 133 s over a path of 49.1 m, and the last keyframe lies
            8 cm from the first.
          </p>
          <Fig id="topdown" caption="The map from above, with the flight path. Walls appear as dense lines. The openings in them are doorways or walls that the camera hardly saw.">
            <Img src="map-topdown.png" width={993} height={571} alt="Top-down scatter plot of map points in grey with the closed flight path in blue" />
          </Fig>
          <Fig id="map3d" wide caption="The map in 3D, coloured by height, with the flight path in orange. A few points lie well below the floor and are clearly wrong.">
            <Img src="map-3d.png" width={1410} height={634} alt="3D scatter plot of the SLAM map coloured by height with the flight path in orange" />
          </Fig>
          <Fig id="kinematics" wide caption="Speed, altitude and yaw rate during the flight, derived from the keyframe poses. The UAV mostly turns on the spot and then flies straight.">
            <Img src="kinematics.png" width={1340} height={550} alt="Three line charts over 133 seconds: linear speed up to 1 m/s, altitude near 1.3 m, yaw rate up to about 54 degrees per second" />
          </Fig>
          <p>
            <Ref fig="kinematics" /> shows the motion. The mean speed is 0.37 m/s and the altitude stays close to 1.3 m. The
            peak of 1.00 m/s is above the commanded limit of 0.8 m/s. It is estimated from differences between
            keyframe poses, so it is sensitive to their timing and to small pose errors.
          </p>
        </Section>

        <Section id="diagnostics">
          <p>
            Before a map can be improved, its faults have to be known. This section examines the point
            cloud <M>{'\\{\\mathbf{p}_i\\}_{i=1}^{N}'}</M> with <M>{'N = 14{,}637'}</M> without using the ground truth.
          </p>

          <h3>Extent and floor</h3>
          <p>The overall shape follows from the sample covariance matrix</p>
          <Eq id="cov">{'\\mathbf{C} = \\frac{1}{N-1}\\sum_{i=1}^{N}(\\mathbf{p}_i-\\bar{\\mathbf{p}})(\\mathbf{p}_i-\\bar{\\mathbf{p}})^{T}.'}</Eq>
          <p>
            Its principal axes explain 72.0%, 25.5% and 2.6% of the variance, as expected for a flat, elongated building. A plane fitted
            to the floor with RANSAC <Cite of="ransac" /> is tilted by only 0.28° against the vertical axis, so the map is
            level. Of all points, 98 (0.67%) lie more than 5 cm below this plane, the deepest by 2.93 m.
          </p>

          <h3>Density</h3>
          <p>
            The map is very uneven. At a voxel size of 0.25 m, only 2.9% of the bounding volume is occupied, and an occupied
            voxel holds between 1 and 28 points (<Ref tab="voxel" />). Points gather on textured walls
            (<Ref fig="heatmap" />). The mean distance to the 20 nearest neighbours has a median of 0.28 m, but a long tail reaches 4.23 m
            (<Ref fig="knn" />). A single density threshold would therefore delete good points in sparse areas.
          </p>
          <Fig id="heatmap" wide caption="Point density from above in cells of 0.25 m, on a logarithmic scale. Textured walls dominate, while open floor and plain walls are thinly covered.">
            <Img src="density-heatmap.png" width={1372} height={432} alt="Heat map of point density with bright lines along the walls of the laboratory" />
          </Fig>
          <Table id="voxel" caption="Occupancy of the bounding volume. The coefficient of variation (CV) of points per occupied voxel measures how uneven the map is." head={['Voxel size', 'Occupied', 'Share', 'Median', 'Maximum', 'CV']} rows={[
            ['0.10 m', '10,157', '0.32%', '1', '24', '0.69'],
            ['0.25 m', '6,023', '2.89%', '2', '28', '0.96'],
            ['0.50 m', '2,936', '10.99%', '3', '89', '1.29'],
          ]} />
          <Fig id="knn" wide caption={<>Mean distance to the <M>k</M> nearest neighbours. <b>Left:</b> histogram. <b>Right:</b> cumulative
            distribution. The vertical lines mark the 95th, 99th and 99.5th percentile for <M>{'k = 20'}</M>.</>}>
            <Img src="knn.png" width={1387} height={315} alt="Histogram and cumulative distribution of the mean neighbour distance for 10, 20 and 30 neighbours" />
          </Fig>

          <h3>Connectivity</h3>
          <p>
            DBSCAN <Cite of="dbscan" /> groups points that are linked by dense neighbourhoods. <Ref tab="dbscan" /> shows
            that the outcome depends strongly on the radius <M>{'\\varepsilon'}</M>. At 0.25 m the map breaks into 182
            clusters, and 42% of the points count as noise. At 0.60 m most of the map is one component. The noise
            label at 0.40 m (<Ref fig="dbscan" />) covers much of the upper walls and is therefore no reliable sign of a wrong point.
          </p>
          <Table id="dbscan" caption={<>DBSCAN clusters for three radii, with at least 10 points per neighbourhood.</>} head={['Radius', 'Clusters', 'Largest cluster', 'Noise points', 'Noise share']} rows={[
            ['0.25 m', '182', '1,110', '6,168', '42.1%'],
            ['0.40 m', '128', '4,346', '2,341', '16.0%'],
            ['0.60 m', '21', '11,273', '404', '2.8%'],
          ]} />
          <Fig id="dbscan" wide caption={<>DBSCAN with <M>{'\\varepsilon = 0.4'}</M> m. The largest cluster is blue, the 127 smaller clusters are orange and noise is red.</>}>
            <Img src="dbscan.png" width={1360} height={620} alt="3D point cloud with one blue cluster in the main lab, many orange clusters and scattered red noise points" />
          </Fig>

          <h3>Local geometry</h3>
          <p>
            The eigenvalues <M>{'\\lambda_1 \\ge \\lambda_2 \\ge \\lambda_3'}</M> of the covariance of each point’s
            neighbourhood describe whether it looks like a line, a plane or a shapeless cloud:
          </p>
          <Eq id="eigen">{'\\text{linearity} = \\frac{\\lambda_1-\\lambda_2}{\\lambda_1},\\quad \\text{planarity} = \\frac{\\lambda_2-\\lambda_3}{\\lambda_1},\\quad \\text{scattering} = \\frac{\\lambda_3}{\\lambda_1}.'}</Eq>
          <p>
            With 20 neighbours, the medians are 0.53, 0.37 and 0.06. Most neighbourhoods are thin, which supports a
            description by planes. High scattering is most common in the outer parts of the
            map (<Ref fig="scattering" />).
          </p>
          <Fig id="scattering" caption="The map coloured by scattering with 20 neighbours. Dark points lie on thin, regular surfaces and bright points in clutter. The lower edge of the view is cropped.">
            <Img src="scattering.png" width={1204} height={436} alt="3D point cloud coloured from dark to yellow by local scattering" />
          </Fig>

          <h3>Influence of the flight</h3>
          <p>
            Half of all points lie within 1.81 m of the nearest keyframe, and none is further away than 7.58 m
            (<Ref fig="distance" />). The distance to the camera is only weakly correlated with scattering
            (<M>{'r = 0.17'}</M>), so it does not explain the wrong points on its own. The number of points around the
            UAV is likewise only weakly correlated with its speed (<M>{'r = 0.15'}</M>) and yaw rate (<M>{'r = -0.24'}</M>)
            within a radius of 3 m (<Ref fig="motion" />). At these speeds, map density seems to depend more on what the camera sees than on
            how the UAV moves.
          </p>
          <Fig id="distance" wide caption={<><b>Left:</b> distance from each map point to the nearest keyframe. <b>Right:</b> the same
            distance against scattering, coloured by height above the fitted floor.</>}>
            <Img src="camera-distance.png" width={1388} height={318} alt="Histogram of distances peaking near 1.3 metres, and a scatter plot of distance against scattering" />
          </Fig>
          <Fig id="motion" wide caption="Number of map points within 3 m and 5 m of the UAV, with its speed and absolute yaw rate. The horizontal axis is the flight time in seconds.">
            <Img src="density-motion.png" width={1370} height={545} alt="Three line charts over flight time: local point count, linear speed and absolute yaw rate" />
          </Fig>
        </Section>

        <Section id="enhancement">
          <p>
            The diagnosis suggests two steps: judge each point by several clues at once, and then describe the building by
            planes. Ground truth is used only to train and test the filter and to score the result. Finding and filling the
            surfaces uses the SLAM map alone.
          </p>

          <h3>Learned point filter</h3>
          <p>
            A point counts as wrong when it is more than 10 cm from the nearest true surface, which holds for about 7% of the
            map. A random forest <Cite of="forest" /> with 300 trees predicts this label from the point’s surroundings: distances
            to its neighbours, thickness and extent of the local surface, distance to that surface, and distance to the nearest
            keyframe. The forest that judges a room is trained only on the other rooms. Points with a predicted probability of
            at least 0.5 of being wrong are removed.
          </p>
          <p>
            Three methods without training serve as baselines: statistical outlier removal <Cite of="sor" />, Local Outlier
            Factor <Cite of="lof" /> and Isolation Forest <Cite of="iforest" />.
          </p>

          <h3>Plane extraction and surface inference</h3>
          <p>
            The map is first turned so that its walls run along the axes. Points on one wall share a coordinate, which
            appears as a peak in a histogram. DBSCAN separates pieces on the same plane, and only wide and tall pieces are
            accepted as walls. Each plane is divided into cells of 5 cm. In the manner of Bayesian kernel
            inference <Cite of="bgk" />, map points near a cell count as evidence for a surface, and lines of sight through the cell count against it:
          </p>
          <Eq id="surface">{'p = \\frac{\\sum k(\\text{points}) + 0.3}{\\sum k(\\text{points}) + w\\sum k(\\text{lines of sight}) + 0.9},'}</Eq>
          <p>
            where <M>k</M> is a Gaussian kernel and <M>{'w = 1.5'}</M>. A cell is filled when <M>{'p > 0.5'}</M>. A line of
            sight runs from a keyframe to a point it could see. It passes through a doorway but not through a wall, and this
            keeps doorways open. The saved map does not record which keyframe saw which point, so nearby keyframes that had it
            in view are used.
          </p>
          <p>
            Floor and ceiling fill the rooms that can be reached from the flight path without crossing a wall. Furniture is
            filled only close to measured points, because its shape cannot be assumed. Every cell is marked
            as <em>measured</em>, with map points within about 10 cm, or <em>inferred</em>.
          </p>

          <h3>Evaluation</h3>
          <p>
            The reference is the exact geometry of the simulated laboratory, limited to surfaces that the camera could see
            during the flight. Following common practice for 3D reconstruction <Cite of="tanks" />, accuracy <M>P</M> is the
            share of map points within a tolerance of a true surface, and completeness <M>R</M> is the share of the true
            surface within the same tolerance of the map. Their harmonic mean is the F-score:
          </p>
          <Eq id="fscore">{'F = \\frac{2PR}{P+R}.'}</Eq>
        </Section>

        <Section id="results">
          <h3>Point filter</h3>
          <p>
            The random forest separates wrong from good points better than every baseline, in rooms it was not trained
            on (<Ref tab="filter" /> and <Ref fig="filter" />). When each method removes the same 900 points, the forest finds 46% of the wrong
            points and statistical outlier removal finds 25%. The most important features are distances to the locally fitted plane
            and to the nearest neighbour.
          </p>
          <Table id="filter" strong={0} caption="Detection of wrong points. For the last two columns, every method removes the same number of points." head={['Method', 'ROC AUC', 'Average precision', 'Wrong points found', 'Good points lost']} rows={[
            ['Random forest (unseen rooms)', '0.921', '0.492', '46.4%', '3.2%'],
            ['Statistical outlier removal', '0.780', '0.233', '25.3%', '4.8%'],
            ['Local Outlier Factor', '0.669', '0.169', '18.6%', '5.2%'],
            ['Isolation Forest', '0.631', '0.114', '14.0%', '5.6%'],
          ]} />
          <Fig id="filter" wide caption={<><b>Left:</b> precision against recall for finding wrong points. <b>Right:</b> the ten most
            important features of the random forest. The number at the end of a name is the number of neighbours.</>}>
            <Img src="filter.png" width={1320} height={465} alt="Precision-recall curves of four filters with the random forest highest, and a bar chart of feature importance" />
          </Fig>

          <h3>Enhanced map</h3>
          <p>
            The enhanced map has 339,717 points. At a tolerance of 10 cm, completeness rises from 19.5% to 85.5% and
            accuracy from 93.2% to 99.2% (<Ref tab="scores" /> and <Ref fig="scores" />). At the stricter tolerance of 5 cm, the F-score rises
            from 9.2% to 86.5%. Walls are closed and doorways stay open (<Ref fig="plan" />).
          </p>
          <Table id="scores" caption="Accuracy, completeness and F-score in percent, for tolerances of 5 cm and 10 cm." head={['Map', 'Acc. 5 cm', 'Comp. 5 cm', 'F 5 cm', 'Acc. 10 cm', 'Comp. 10 cm', 'F 10 cm']} rows={[
            ['SLAM map', '81.2', '4.9', '9.2', '93.2', '19.5', '32.3'],
            ['After the filter', '84.6', '4.7', '9.0', '96.1', '18.7', '31.4'],
            ['Enhanced, no filter', '96.7', '80.3', '87.8', '99.2', '87.5', '93.0'],
            ['Enhanced map', '96.0', '78.7', '86.5', '99.2', '85.5', '91.8'],
          ]} />
          <Fig id="scores" wide caption="Scores at a tolerance of 10 cm. Surface inference brings the large gain in completeness.">
            <Img src="scores.png" width={1277} height={315} alt="Bar charts of accuracy, completeness and F-score for the SLAM map, the filtered map and the enhanced map without and with the filter" />
          </Fig>
          <Fig id="plan" wide caption={<>A horizontal slice from 0.3 m to 2.9 m above the floor. <b>Left:</b> the SLAM map.{' '}
            <b>Right:</b> the enhanced map with walls (blue) and objects (orange). The grey line is the flight path.</>}>
            <Img src="enhanced-topdown.png" width={1400} height={554} alt="Two floor plans: sparse SLAM points on the left, straight closed walls with doorways on the right" />
          </Fig>

          <h3>Effect of the filter</h3>
          <p>
            The ablation in <Ref tab="scores" /> gives an unexpected result. On its own, the filter raises accuracy by about 3 percentage
            points. In the full pipeline it does not help: without it, the F-score is slightly higher, at 93.0% against 91.8%
            with a tolerance of 10 cm. A likely reason is that plane extraction already ignores most isolated points, while the filter also removes some good
            points that support thinly observed walls. The filter remains useful when the point cloud itself is the product.
          </p>

          <h3>Kinds of surface</h3>
          <p>
            <Ref tab="parts" /> separates the filled cells. Inferred cells make up 72% of the surface and are
            almost as accurate as measured ones. This reflects the building, whose surfaces are flat and at right angles. Objects are the weak
            part: completeness is 93.0% for the building but only 48.0% for furniture and objects.
          </p>
          <Table id="parts" caption="Accuracy of the filled cells by kind of surface and by origin." head={['Cells', 'Number', 'Within 5 cm', 'Within 10 cm']} rows={[
            ['Floor', '95,771', '99.0%', '99.2%'],
            ['Ceiling', '95,771', '99.0%', '99.2%'],
            ['Walls', '141,057', '93.3%', '99.6%'],
            ['Objects', '2,719', '71.7%', '90.6%'],
            ['Measured', '95,283', '97.8%', '99.8%'],
            ['Inferred', '240,035', '95.8%', '99.2%'],
          ]} />
        </Section>

        <Section id="limitations">
          <ul>
            <li><b>Simulation only.</b> The cameras have no lens distortion, motion blur or automatic exposure, and nothing in the
              laboratory moves. Real images will be harder.</li>
            <li><b>One building.</b> The settings of the enhancement were chosen on a map of this laboratory. The filter was
              tested on unseen rooms, but not on an unseen building. Scores in a different building are likely to be lower.</li>
            <li><b>Flat, rectangular surfaces.</b> The method assumes walls at right angles. Curved or slanted walls would be missed.</li>
            <li><b>Inferred surfaces.</b> Most of the enhanced map was never measured. It suits visualisation and coarse planning,
              but obstacle avoidance needs live depth.</li>
            <li><b>Few runs.</b> The enhancement scores come from one map, and <Ref tab="slam" /> rests on a small number of flights. No
              confidence intervals are given.</li>
            <li><b>No closed loop.</b> The UAV flies on the simulator’s exact position, not on the SLAM estimate, and it has no
              obstacle avoidance.</li>
          </ul>
        </Section>

        <Section id="conclusion">
          <p>
            A stereo camera and ORB-SLAM3 are enough to map the simulated laboratory to within a few centimetres, but the
            map covers only a fifth of the visible surfaces at a tolerance of 10 cm. Because buildings consist largely of planes, most of the rest can be
            inferred from the sparse points and the lines of sight. The learned filter is the best of the four tested at
            finding wrong points, yet the surface model provides the gain in coverage.
          </p>
          <p>
            The next steps are to add the IMU for visual-inertial SLAM, to fly on the SLAM estimate, and to detect objects in
            the images. Detected objects could replace the weakest part of the present map, the furniture, and lead to
            semantic mapping and autonomous exploration.
          </p>
        </Section>

        <section id="reproducibility">
          <h2>Reproducibility</h2>
          <p>
            The simulation, the SLAM package, the notebooks and the map analysed here are in
            the <a href={paper.codeUrl}>project repository</a>. With PX4, ORB-SLAM3 and the workspace built, three
            terminals record a map:
          </p>
          <pre tabIndex={0}><code>{`# 1. Laboratory, UAV and flight control
ros2 launch uav_bringup simulation.launch.py

# 2. SLAM. Wait for "Status: tracking"
ros2 launch uav_slam orb_slam3.launch.py rviz:=true

# 3. Take off, fly through every room, land and save the map
ros2 run uav_slam map_route.py`}</code></pre>
          <p>
            The diagnosis and the enhancement are Jupyter notebooks that read the saved map and need no ROS installation.
            The code is licensed under Apache 2.0, except the SLAM package, which is licensed under GPLv3 as ORB-SLAM3 is.
          </p>
        </section>

        <section id="citation">
          <h2>Citation</h2>
          <pre tabIndex={0}><code>{bibtex}</code></pre>
          <CopyCitation />
        </section>

        <section id="references">
          <h2>References</h2>
          <ol className="references">
            {Object.entries(references).map(([id, [authors, title, venue, url]], i) => (
              <li key={id} id={`ref-${id}`}>
                <span>[{i + 1}]</span>
                <span>{authors}, “{url ? <a href={url}>{title}</a> : title},” {venue}.</span>
              </li>
            ))}
          </ol>
        </section>
      </main>
    </div>
  )
}
