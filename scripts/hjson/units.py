"""Units, types, and new names of the parameters in the old input files."""

# The unit that the programs use, by parameter. '' means no unit. Names with
# numbers at the end are listed without them.
UNITS = {}


def _add(unit, names):
    for name in names.split():
        assert name not in UNITS, name
        UNITS[name] = unit


_add('m', '''
    MECHjointConnectionDist MECHmoduleConnectionDist MECHpartConnectionDist
    VPfarDistance VPfocalDistance VPnearDistance VPposition anchorPt
    approachDist blendDist bodyHeight bodyPt center dragDist eyePos farClip
    flatHeight flatLength goalX goalY grabApproach grabDist grainSize h hOffset
    initPos initX initY initZ inspectionStandoff len linkSize lookAt
    maxRockDiameter maxXerror minRockDiameter nearClip origin originPos
    panelThickness posThresh radius resolution restLength size springAnchor
    stepHeight stepLength stepStart stepWidth stride terrainAmplitudeL
    terrainAmplitudeR terrainOrigin terrainSizeX terrainSizeY
    terrainWavelengthL terrainWavelengthR tol transitionDist trussThickness
    tubeDiameter vOffset viaTol xs ys''')
_add('m_per_s', '''
    driveSpeed maxTipVel maxVThresh maxVel maxVelocity speed travelVel vTol vel
    vtol''')
_add('m_per_s2', 'acc accMax driveAcc g gX gY gZ gravity maxAcc')
_add('rad', '''
    VPangle VPheightAngle angleTol angularResolution approachAngle az dragAngle
    driveThresh el grabAngle orientationThresh rz''')
_add('deg', '''
    fov internalFriction maxPitch maxRoll slope slopeHeading steeringThresh''')
_add('rad_per_s', 'maxJointVel maxOmega maxTipOmega omega')
_add('rad_per_s2', 'driveMaxAcc maxOmegaDot omegaDot')
_add('deg_per_s2', 'steeringMaxAcc')
_add('s', '''
    collisionCheckInterval commTimeout creationTimeout displayDt dt endTime
    initTime maxCaseTime maxDt maxRealtime maxTotalTime minDt pathTimeout
    simTimeout stressCheckInterval timeLimit''')
_add('h', 'runTime')
_add('kg', 'massFilterMax massFilterMin payloadMass')
_add('kg_per_m3', 'bulkDensity')
_add('N', 'toolForce')
_add('Nm', 'toolTorque')
# totalTraverseKm has its unit in the name already.
_add('', '''
    KImultiplier Nc Ng Nq VPaspectRatio VPaxis VPorientation
    adaptiveMutationTimeConstant armCost attMutationRate background bar
    baseCost chainCost cohesion color cpXoverRate cullFraction cullRate
    defaultMuD defaultMuS deletionRate driveKat driveKi driveKp driveKv driveKvi
    driveKvt dryFriction dynamicErrorTol dynoJointVelTol em forceScale
    gradientStepSize graspWeight groundMuD groundMuS ignoreLimitThresh inertia
    initI initJ initK initQ initR initialQ insertionRate kHeading ka ka0 kd ki
    kp kr ks ks0 kv kv0 kvi kvt lambda0 ld minRate minSingularValue momentScale
    mu muD muS originOrientation paramMutationRate paramXoverRate
    permutationRate pullWeight qkd qks replacementRate rockMuD rockMuS
    simChainCost steeringKat steeringKi steeringKp steeringKv steeringKvi
    steeringKvt totalTraverseKm transitionWeight viscousFriction vup
    walkingWeight xoverRate
    metricMax metricMin metricScale metricThresh metricWt
    afdi max maxMutationP min scale thresh wt''')

# Units that differ from the above in a section or component class. The solvers
# apply their tolerance to the whole state.
SECTION_UNITS = {(section, 'tol'): '' for section in '''
    euler midpoint rk rk4 rungeKutta rungeKutta4 rungeKuttaFehlberg'''.split()}

# Integers that are flags. The new files have true and false for them.
FLAGS = set('''
    PEdisplayPaths PEdisplayPoints PElowDetailDisplay PEshowWorldAxes
    USE_OLD_DERIV USE_VEL_ERROR VPreadParams addCfgLinks addDisplayPolys
    addDynamicJointFriction addJointConstraints addJointLimitConstraints
    addJointLimits addRigidConstraint addSlope addStaticJointFriction
    addTetherConstraint addTimer addToDS alignPayload alwaysUpdate baseFixed
    bombOnError bombOnWarning cfgUseLimits checkExternalCollisions
    checkJointLimits checkLinkCollisions computeConnectionForces
    computeLinkPath constraintApplyImpluses constraintApplyImpulses
    constraintComputeForces constraintUseCorrections constraintUseIter
    createITris dcAddLinks displayConnectionForces displayFreeAxes
    displayPartAxes displayPaths displayPoints displayUsedAxes displayWorldAxes
    doBaseMoves doGradientDescent doSubgraphFixing drawWorldAxes enabled
    failOnCollision fillAtStartOfGroup findPosesForPaths fudgeInertials
    idealLegs levelBody lockPrismaticJoints lockRevoluteJoints
    logAllOptimalSets logPopulation lowDetailDisplay onlyFirst
    patchAverageNormals perPolyColors
    preventDuplicates preventInitialPose printState readFitness readObstacles
    readPath readPlannerObstacles readPopulation readState recordFrames
    reevaluatePopulation relativeToBase reuseEmbryos saveAfterDecimation
    saveAndQuitAfterCreation scaleMetrics setVelocity shortCircuit showWorldAxes
    smoothShading startPaused stopAfterWalking stopAtMax useAdaptiveMutation
    useAppliedForce useDisplay useDynamicSimulation useDynamics useFeatherstone
    useFeatherstoneConstraints useFullWidth useGravity useKinematicFriction
    useLock useLowDetail useMassProportionalGains useMaxV usePayload
    useRearForCompletion useRolling useSVDforSRI useSameTol useSpring
    useTetherImpulses verbose'''.split())

# Variables with one of these endings each become an array.
VECTORS = {name: 'XYZ' for name in '''
    VPaxis VPposition anchorPt bodyPt center eyePos gravity initPos linkSize
    lookAt origin originPos springAnchor terrainOrigin toolForce toolTorque
    vup'''.split()}
VECTORS.update({name: 'RIJK' for name in
                'VPorientation initQ initialQ originOrientation'.split()})
VECTORS.update({'background': 'RGB', 'color': 'RGB'})

# Numbered variables that become an array of values: old name, new name.
VALUE_ARRAYS = {
    'auxFunc': 'auxFuncs',
    'az': 'az',
    'cfg': 'cfgLabels',
    'el': 'el',
    'orientationThresh': 'orientationThresh',
    'plugin': 'plugins',
    'posThresh': 'posThresh',
}

# Numbered variables that together become an array of objects:
# old name -> (name of the array, name of the member).
OBJECT_ARRAYS = {
    'initFunc': ('libraries', 'initFunc'),
    'libraryName': ('libraries', 'name'),
    'taskParamComponentLabel': ('taskParams', 'component'),
    'taskParamVariableName': ('taskParams', 'variable'),
}
for _name in 'Max Min Mode Name Op Priority Scale Thresh Wt'.split():
    OBJECT_ARRAYS['metric' + _name] = ('metrics', _name.lower())
# Like moduleName1_0; the second number is the index.
PAIR_ARRAYS = {
    'moduleName1': ('illegalPairs', 'module1'),
    'moduleName2': ('illegalPairs', 'module2'),
    'connectorID1': ('illegalPairs', 'connector1'),
    'connectorID2': ('illegalPairs', 'connector2'),
}

# Numbered sections that become an array of objects.
SECTION_ARRAYS = {
    'cfg': 'cfgs',
    'component': 'components',
    'evComponent': 'components',
    'metric': 'metrics',
    'pmComponent': 'pmComponents',
    'testCase': 'testCases',
}

# Counts that are not needed any more, and the array that they belong to. They
# stay if they are smaller than the array.
COUNTS = {
    'numIllegalPairs': 'illegalPairs',
    'numMetrics': 'metrics',
    'numTaskParams': 'taskParams',
    'numTestCases': 'testCases',
}
# Variables that no program needs any more.
DROPPED = {'newComponentSpec', 'newEvComponentSpec', 'newMetricSpec',
           'numComponents', 'numLibs'}

RENAMED = {'minRockDimeter': 'minRockDiameter',
           'constraintApplyImpluses': 'constraintApplyImpulses',
           'fdfFileName': 'fdfFilename', 'mdfFileName': 'mdfFilename',
           'obstacleFile': 'obstacleFilename'}

# The lists of names in the programs.
ENUMS = {
    'commandMode': ['STOP', 'DRIVE', 'TURN', 'ROTATE', 'SEEK_GOAL'],
    'distType': ['COVERAGE_10', 'COVERAGE_20', 'COVERAGE_30', 'COVERAGE_40'],
    'materialType': ['ROCK', 'SOIL', 'SNOW'],
    'metricMode': ['MIN', 'MAX', 'AVG', 'RMS', 'INTEGRAL'],
    'mode': ['MIN', 'MAX', 'AVG', 'RMS', 'INTEGRAL'],
    'selectionMode': ['weightedSum', 'cdf', 'mdf', 'req'],
}
SECTION_ENUMS = {
    ('terrainGenerator', 'mode'):
        ['FROM_EVALUATOR', 'FLAT', 'SINUSOID', 'RANDOM'],
}

# Properties of components.
_ACTUATOR = {'l': 'length_m', 'd': 'diameter_m', 'm': 'mass_kg',
             'ct': 'contTorque_Nm', 'v': 'maxVel_rpm', 'I': 'inertia_kgm2'}
PROPERTIES = {
    'rotaryActuator': dict(
        _ACTUATOR, mt='stallTorque_Nm', i0='noLoadCurrent_A',
        R='resistance_Ohm', kt='torqueConstant_Nm_per_A',
        ks='speedConstant_rpm_per_V', g='speedTorqueGradient_rpm_per_Nm'),
    'gearBox': dict(
        _ACTUATOR, mt='maxTorque_Nm', momt='momTorque_Nm',
        nt='nominalTorque_Nm', r='ratio', e='efficiency',
        rpm1='testVel1_rpm', rpm2='testVel2_rpm', e2='efficiency2',
        dryFriction='dryFriction_Nm', stiction='stiction_Nm',
        viscousFriction='viscousFriction_Nms_per_rad'),
    'linearActuator': {
        'l': 'length_m', 'd': 'diameter_m', 'm': 'mass_kg',
        'mf': 'stallForce_N', 'cf': 'contForce_N', 'v': 'maxVel_m_per_s',
        'i0': 'noLoadCurrent_A', 'R': 'resistance_Ohm',
        'kt': 'forceConstant_N_per_A', 'ks': 'speedConstant_m_per_s_per_V',
        'g': 'speedForceGradient_m_per_s_per_N'},
    'leadScrew': {'d': 'diameter_m', 'k': 'distPerAngle_m_per_rad',
                  'mpl': 'massPerLength_kg_per_m', 'mf': 'maxForce_N',
                  'e': 'efficiency', 'lead': 'lead_m',
                  'bucklingConstant': 'bucklingConstant_Nm2'},
    'material': {'d': 'density_kg_per_m3', 'e': 'elasticModulus_Pa',
                 'g': 'shearModulus_Pa', 'sy': 'yieldStrength_Pa'},
    'fileGeometry': {name: name for name in ('mpolyFile', 'bpolyFile',
                                             'dpolyFile')},
}
