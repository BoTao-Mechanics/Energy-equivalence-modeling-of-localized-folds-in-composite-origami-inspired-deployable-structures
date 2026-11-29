classdef OrigamiSolver < handle
    properties

%%%%%%%%%%%%%%%%%%%%%%%  User Defined Variables  %%%%%%%%%%%%%%%%%%%%%%%%

        %% Origami Geometrical Properties        
        % nodal coordinates of the original origami
        node0; 
        
        % panel connectivity of the orignal origami
        panel0;
        
        % mesh2D3D is used to determine how the additional crease structure
        % is generated,2D means center bars are genertaed through using an 
        % averaged vector, 3D means the center bars are located at the 
        % original positoin.
        % 3 3D, 2 2D
        mesh2D3D=2;
        
        % compliantCreaseOpen is used to determine if compliant crease
        % model should be used or not
        % 1 means include compliant crease model
        % 0 means using concentrated hinge model        
        compliantCreaseOpen=1;
        
        % crease width to generate the geometry of the compliant 
        % crease origami;
        creaseWidthVec;
        
        % nodal coordinates of the meshed origami
        % sometime user is expected to directly edit it to correct the
        % minor imperfection from the automated meshing
        newNode
        
        % initialize folding sign
        % when modeling structures with initial 3D shapes, the folding
        % directions can be wrong. This vector can be used to regulate that
        % behavior manually.
        initialFoldSign=1;
        
        
        %% Origami Mechanical Properties
        % Young's modulus of panel
        panelE
        
        % Young's modulus of creases
        creaseE
        
        % Poisson ratio of panel
        panelPoisson
        
        % Poisson ratio of crease
        creasePoisson
        
        % stores the thickness of panel
        panelThickVec
        
        % stroes the thickness of creases
        creaseThickVec
        
        % Diagonal Rate is the factor that determine how much diagonal 
        % springs are stiffer than horizontal ones.
        diagonalRate=4

        % If true, the crease region is parameterized directly by
        % equivalent laminate stiffnesses instead of a reference modulus
        % and equivalent areas.
        useEquivalentCreaseStiffness = false

        % Equivalent laminate stiffnesses used by the compliant crease
        % model when useEquivalentCreaseStiffness is true.
        % Units: A_x [N/m], A_66 [N/m], D_x [N*m]
        creaseAxialStiffnessX = []
        creaseShearStiffness = []
        creaseBendingStiffnessX = []
        
        % Composite natural TRAC boom: independent modal calibration.
        % This is active only for compliantCreaseOpen == 0.
        % It reuses the existing N5B8 rotational hinges without adding DOFs.
        naturalTRACTorsionOpen = false

        % Effective free-warping Saint-Venant rigidity of the REAL TRAC
        % cross-section [N*m^2] (may be obtained from Abaqus).
        naturalTRACGJ = []

        % Longitudinal bending rigidity of the REAL natural TRAC [N*m^2].
        % Required separately: bending and torsion are different modes.
        naturalTRACBn = []

        % Directions in the planar representative bar-and-hinge pattern.
        % For the supplied example, the beam axis is X, width is Y.
        naturalTRACAxis = [1 0 0]
        naturalTRACTransverse = [0 1 0]

        % Diagnostics from the modal/statically relaxed torsion calibration.
        naturalTRACTorsionDiagnostics = []

        % assumed width for panel to calculate panel bending stiffness
        panelW
        
        % distributing target zero-stress folding between three 
        % rotational srping lines
        zeroStrianDistributionFactor=0.5   

        % nodal mass of origami
        nodalMass=0;
        
       %% Connector Elements
        % Connector Open
        connectorOpen=0
        
        % Connector Stiffness
        connectorK
        
        % Connector Node
        connectorNode

        
       %% Three Node Rot Spring Elements
        % if we are using the spring Open
        threeNodeRotSpringOpen=0
        
        % Stiffness of the spring
        threeNodeRotSpringK=[]
        
        % three nodes of the spring
        threeNodeRotSpringNode=[]

        % rest angle of the spring
        threeNodeRotSpringTheta0=[]     
        
        %% Panel Contact Properties        
        % contact open
        % 1: means consider panel contact;
        % 0: means ignore panel contact
        contactOpen=0
        
        % ke: used to scale the magnitude of potentil
        ke

        % d0edge: d0 for points at the edge
        d0edge

        % d0center: d0 for points at the center
        d0center
        
        
        %% Dynamic Properties
        % density of crease
        densityCrease
        
        % density of panel
        densityPanel               
        
        
       %% Ploting properties        
        % the viewing angle for plotting
        viewAngle1=15;
        viewAngle2=30;
        
        % holdtime for video rendering
        holdTime=0.01;
        
        % the range of the axis
        displayRange=1;
        
        % the ratio of the displayed range in the negative region
        displayRangeRatio=0.5;
        
        % whether to show the numbers
        showNumber = 1;
        
        % the color of faces for showing the numbering
        faceColorNumbering = [0.5,0.1,0.1];
        
        % the color of faces when ploting animation and deformed
        % configuration
        faceColorAnimation = 'yellow';
        
        % transparency of faces for showing the numbering
        faceAlphaNumbering = 0;
        
        % transparency of faces when ploting animation and deformed
        % configuration
        faceAlphaAnimation = 1;
        
        % Alpha of the edge for deformed configuration
        deformEdgeShow = 1;
        
        % image size and location
        x0=10;
        y0=10;
        width=500;
        height=500;      
        
        % Plot the Bars
        plotBars=0;
        
        % Plot the Bars
        plotUndeformedShape=1;
      
        
        %% Origami Loading Controller
        loadingController={}
        
        % This controls if the solver will continue the solving to the
        % next sequence without initialization
        continuingLoading=0;
        
%%
%%%%%%%%%%%%%%%%%%%%%%%% Internal Varialbles %%%%%%%%%%%%%%%%%%%%%%%%%%%        
        
        %% Origami Geometrical Properties     
        % the total number of creases in the original origami
        oldCreaseNum;
        
        % the two node of each crease in the original origami
        oldCreaseConnect;
        
        % the type of each crease in the original origami
        oldCreaseType;
        
        % the panel connectivity of the meahsed origami
        newPanel
        
        % [barType]: the type of the new bars;
        %       [1] Panel Bars
        %       [2] Vertical Crease Bars that connect different panels
        %       [3] Diagonal Crease Bars
        %       [4] Horizontal Crease Bars
        %       [5] Panel Diagonal Bars
        barType
        
        % [barConnect]: the two nodes that connects a bar;
        barConnect
        
        % conentivity information of the rotaional springs;
        sprIJKL                
       
        % type1BarNum: total number of panel bars;
        type1BarNum
        
        % panelInerBarStart: Number of the first type [5] bars;
        panelInnerBarStart
        
        % centerNodeStart: Number of the first node at the center of paenl;
        centerNodeStart
        
        % [newNode2OldNode]: mapping between the new node and the old node;
        newNode2OldNode
        
        % [newCrease2OldCrease]: mapping between the new crease and the 
        % old crease;
        newCrease2OldCrease
        
        % [newPanel2NewBar]: mapping the New Panel Number to the new Node 
        % Number for speeding the assembly of thermal matrix;
        newPanel2NewBar
   
        % [newPanel2OldPanel]: mapping between the new panel and the 
        % old panel;
        newPanel2OldPanel
        
        % panelNum: total number of new panels;
        newPanelNum
        
        % how ith old crease are further divided into different new 
        % rotaional springs;
        creaseRef
        
        % the length of each bar
        barLength
        
        
       %% Internal Mechanical Properties (New add)
        % the area of each bar (retained for backwards compatibility and plotting)
        barArea

        % equivalent axial rigidity (EA) of each bar
        barAxialRigidity
        
        % the rotational stiffness of each spring
        sprK        
            
        % stress free angle of creases
        currentRotZeroStrain
        
        % the zero strain folding angle of a crease
        currentSprZeroStrain  
        
        % current displacement filed
        currentU        
       
        % current external loading applied on structre
        currentAppliedForce    
        
        % composite material stiffness (in plane)
        LaminateA
        % composite material stiffness (out of plane)
        LaminateD
        
        % panel and crease thickness
        creaseThickness
        panelThickness
        
    end
    
    methods
        
%%
%%%%%%%%%%%%%%%%%%%%%% Methods for User to call  %%%%%%%%%%%%%%%%%%%%%%%%
        
        %% Meshing related fucntions
        
        % analyze the input node0 and panel0 for meshing
        Mesh_AnalyzeOriginalPattern(obj)    
        
        % Generate the meshed geometry of the system
        Mesh_Mesh(obj)
        
        
        %% Ploting related methods
        
        % Plot the un-meshed origami pattern
        Plot_UnmeshedOrigami(obj)
        
        % Plot the meshed origami pattern
        Plot_MeshedOrigami(obj)
        
        % Plot the deformed shape and deformation history of origami
        Plot_DeformedShape(obj,undeformedNode,deformNode)
        Plot_DeformedShapeTemp(obj,thermal,newNode,deformNode,T)
        Plot_DeformedHis(obj,undeformedNode,UhisLoading)
        Plot_DeformedHisTemp(obj,beforeLoadingNode,UhisThermal,temperatureHistory)
        
        Plot_BarStrain(obj,loadController)
        
        % Plot the detail loading information
        Plot_LoadHis(obj,loadHis,UhisLoading)
        Plot_Energy(obj,UhisLoading,strainEnergyLoading)
        Plot_ContactForce(obj,undeformedNode,deformNode,contactForce)
        Plot_LoadAndReaction(obj,undeformedNode,deformNode,...
            load,supp,nodeForce,loadForce)
        
        
       %% Solve the loading process
        Solver_Solve(obj)
        
        
        
%%
%%%%%%%%%%%%%%%%%%%%%%%%%% Internal Methods  %%%%%%%%%%%%%%%%%%%%%%%%%%%%%

        %% Meshing methods
        
        % generate creaseRef matrix used for calculating the contact
        Mesh_NumberingForContact(obj);

        % calcualte the barLength 
        Mesh_BarLength(obj);
        
        % Calculate the mechanial properties
        Mesh_MechanicalProperty(obj);
        
        % calculate the zero strain folding of rotational springs
        sprZeroStrain=Mesh_CalculateZeroStrainFolding(obj,rotZeroStrain);
        
        
        %% Bar elements
        [Tbar]=Bar_GlobalForce(obj,U,Nbar,Cbar,barLength,barConnect,newNode);
        [Kbar]=Bar_GlobalStiffAssemble(obj,U,Nbar,Cbar,barLength,barConnect,newNode);
        [Ex]=Bar_Strain (obj,U,newNode,barArea,barConnect,barLength);
        [Nbar,Cbar]= Bar_Cons(obj,Ex);
        
        
        %% Spr elements
        [M,sprKadj]= Spr_Cons(obj,sprTargeZeroStrain,theta,...
            sprK,creaseRef,oldCreaseNum,panelInnerBarStart,sprIJKL,...
            newNode,U,compliantCreaseOpen);
        [Tspr]=Spr_GlobalForce(obj,U,M,sprIJKL,sprKadj,newNode);
        [Kspr]=Spr_GlobalStiffAssemble(obj,U,M,sprIJKL,sprKadj,newNode);
        [theta]=Spr_Theta(obj,U,sprIJKL,newNode);
        
        %% Connector elements
        connectorF=Connector_GlobalForce(obj, currentU, newNode, connectorK, connectorNode);
        connectorKmat = Connector_Stiffness(obj,currentU,newNode,connectorK,connectorNode);
        
        % This is for generating hinge structure for thick panels
        AddHingeForThickPanel(obj,n1,n2,n3,n4,n5,n6,n7,n8,BarArea,BarAreaLong,L,Gap,t,hingeStiff);
        

        %% Three point spring elements
        [TPsprForce,TPsprKmat]= ThreePointSpring_GlobalForceAndStiff(obj,currentU,newNode,sprK,sprNode,sprTheta0);
      


        %% Contact potential
        [Tcontact,Kcontact]=Contact_AssembleForceStiffness(obj,...
            panel0,newNode2OldNode,newNode,U,ke,d0edge,d0center,...
            centerNodeStart,compliantCreaseOpen);
        [Dd2x2,Ddx]=Contact_DerivativeZone0(obj,Point,T1,T2,T3);
        [Dd2x2,Ddx]=Contact_DerivativeZone1(obj,Point,T1,d);
        [Dd2x2,Ddx]=Contact_DerivativeZone2(obj,Point,T1,T2);
        [d,zone,N1,N2]=Contact_P2TDistance(obj,Point,T1,T2,T3);
       
       %% solver for loding              
        
        % Solver for NR loading
        [U,UhisLoading,loadHis,strainEnergyLoading,...
            nodeForce,loadForce,contactForce]=Solver_LoadingNR(obj,nr);
        
        % Solver for MGDCM loading
        [U,UhisLoading,loadHis,strainEnergyLoading,...
            nodeForce,loadForce,contactForce]...
            =Solver_LoadingMGDCM(obj,mgdcm);
        
        % Solver for DC loading
        [U,UhisLoading,loadHis,strainEnergyLoading,...
            nodeForce,loadForce,contactForce]=Solver_LoadingDC(obj,dc);
        
        % Solver for self folding
        [U,UhisAssemble,strainEnergyAssemble,sprTargetZeroStrain,...
            rotTargetZeroStrain]=Solver_Assemble(obj,selfFold);

        % modify the stiffness matrix for support
        [Kwsupp,T]=Solver_ModKforSupp(obj,K,supp,Tinput,elasticSupportOpen,suppElastic,U);
        
        % modify the stiffness matrix for support
        K=Solver_CalcK(obj);
        
    end    
end