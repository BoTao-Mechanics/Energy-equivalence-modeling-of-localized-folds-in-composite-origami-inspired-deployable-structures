function Solver_Solve(obj)

    if obj.continuingLoading==0
        
        % 初始无变形,外载荷
        newNodeNum = size(obj.newNode);
        newNodeNum = newNodeNum(1);
        obj.currentU = zeros(newNodeNum,3);    
        obj.currentAppliedForce = zeros(newNodeNum,3);
        
        % Then calculate the origami mechanical proeprties
        % We first calcualte the folding angle, assume that the current
        % state is stress free. 
        
        if obj.mesh2D3D==2
            obj.currentRotZeroStrain=pi*ones(obj.oldCreaseNum,1);
            obj.currentSprZeroStrain=obj.Spr_Theta(...
                obj.currentU,obj.sprIJKL,obj.newNode);
        else  
            if obj.compliantCreaseOpen==1

                obj.compliantCreaseOpen=0;
                obj.Mesh_Mesh();

                obj.currentRotZeroStrain=pi*ones(obj.oldCreaseNum,1);
                obj.currentSprZeroStrain=obj.Spr_Theta(...
                    obj.currentU,obj.sprIJKL,obj.newNode);

                for i = 1:obj.oldCreaseNum
                    if obj.currentSprZeroStrain(i,1) ~=0
                        obj.currentRotZeroStrain(i)=obj.currentSprZeroStrain(i,1);    
                    end
                end
                
            % Here we mesh the system with no compliant crease, calculate the
            % rotaiton angle for spring elements and then record the numbers as
            % the rotation angle for Rot.
            
                % 几何处理
                obj.compliantCreaseOpen=1;
                obj.Mesh_Mesh();    

            else
                obj.currentRotZeroStrain=pi*ones(obj.oldCreaseNum,1);
                obj.currentSprZeroStrain=obj.Spr_Theta(...
                    obj.currentU,obj.sprIJKL,obj.newNode);

                for i = 1:obj.oldCreaseNum
                    if obj.currentSprZeroStrain(i,1) ~=0
                        obj.currentRotZeroStrain(i)=(obj.currentSprZeroStrain(i,1));
                    end
                end
            end
        
        end
        
        % 赋予折纸力学信息，即等效简化的过程
        obj.Mesh_MechanicalProperty()
        obj.currentSprZeroStrain=obj.Spr_Theta(obj.currentU,obj.sprIJKL,obj.newNode);
    end
    
    % We sequentially reads the items in the loading controller and
    % perform the analysis. The loading history is recorded. 
    totalLoadSsequance = size(obj.loadingController);
    totalLoadSsequance = totalLoadSsequance(1,2);
    
    for loadSequeceNum=1:totalLoadSsequance
        
        % get the temp loading Controller 
        tempController=obj.loadingController{loadSequeceNum};
        analyzeType=tempController{1};
        tempController=tempController{2};  
        
        % 位移控制求解
        if analyzeType=="DC"            
            % perform the displacement controlled loading
            [U,UhisLoading,loadHis,strainEnergyLoading,...
                nodeForce,loadForce,contactForce]=...
                obj.Solver_LoadingDC(tempController); 
            % plot the reults when ploting option is open
            if tempController.plotOpen==1
                obj.Plot_DeformedShape(obj.currentU+obj.newNode, U+obj.newNode);                
            end
            if tempController.videoOpen==1
                obj.Plot_DeformedHis(obj.newNode,UhisLoading); 
            end
            if tempController.detailFigOpen==1                
                obj.Plot_LoadHis(loadHis,UhisLoading)
                obj.Plot_Energy(UhisLoading,strainEnergyLoading);
                obj.Plot_LoadAndReaction(obj.currentU+obj.newNode, ...
                    U+obj.newNode, tempController.load, ...
                    tempController.supp, nodeForce, loadForce);                
                if obj.contactOpen==1
                    obj.Plot_ContactForce(obj.currentU+obj.newNode,...
                    U+obj.newNode,contactForce);
                end
            end             
            % update the current status or origami after loading
            obj.currentAppliedForce=loadForce+obj.currentAppliedForce;  
            obj.currentU=U;
            
            tempController.Uhis=UhisLoading;
            tempController.loadHis=loadHis;
            tempController.strainEnergyHis=strainEnergyLoading;
            
            % 位移控制加载, 角度控制器-->外力加载
        elseif analyzeType=="NR"
            %perform the displacement controlled loading
            [U,UhisLoading,loadHis,strainEnergyLoading,...
                nodeForce,loadForce,contactForce]=...
                obj.Solver_LoadingNR(tempController);
            
            % plot the reults when ploting option is open
            if tempController.plotOpen==1
                obj.Plot_DeformedShape(obj.currentU+obj.newNode, U+obj.newNode);                
            end
            
            if tempController.videoOpen==1
                obj.Plot_DeformedHis(obj.newNode,UhisLoading); 
            end
            
            if tempController.detailFigOpen==1                
                obj.Plot_LoadHis(loadHis,UhisLoading)
                obj.Plot_Energy(UhisLoading,strainEnergyLoading);
                obj.Plot_LoadAndReaction(obj.currentU+obj.newNode, ...
                    U+obj.newNode, tempController.load, ...
                    tempController.supp, nodeForce, loadForce);   
                
                if obj.contactOpen==1
                    obj.Plot_ContactForce(obj.currentU+obj.newNode,...
                    U+obj.newNode,contactForce);
                end
            end             
            % update the current status or origami after loading
            obj.currentAppliedForce=loadForce+obj.currentAppliedForce;  
            obj.currentU=U;
            
            tempController.Uhis=UhisLoading;
            tempController.loadHis=loadHis;
            tempController.strainEnergyHis=strainEnergyLoading;
            
        elseif analyzeType=="SelfFold"             
            % perform the self folding analysis
            [U,UhisAssemble,strainEnergyAssemble,...
                sprTargetZeroStrain,rotTargetZeroStrain]=...
                obj.Solver_Assemble(tempController);
            
            % plot the reults when ploting option is open
            if tempController.plotOpen==1
                obj.Plot_DeformedShape(obj.currentU+obj.newNode, U+obj.newNode);
            end
            
            if tempController.videoOpen==1
                obj.Plot_DeformedHis(obj.newNode,UhisAssemble); 
            end
            
            if tempController.detailFigOpen==1                
                obj.Plot_Energy(UhisAssemble,strainEnergyAssemble);
            end
            
            % update the current status or origami after loading
            obj.currentU=U;
            obj.currentRotZeroStrain=rotTargetZeroStrain;
            obj.currentSprZeroStrain=sprTargetZeroStrain;
            
            tempController.Uhis=UhisAssemble;
            tempController.strainEnergyHis=strainEnergyAssemble;
            
        elseif analyzeType=="Dynamics"
            % 动力学分析：直接从当前构型出发
            U0plot = obj.currentU;
            [U,Uhis]=obj.Solver_Dynamics(tempController);
            
            if tempController.plotOpen==1
                obj.Plot_DeformedShape(U0plot+obj.newNode, U+obj.newNode);
            end
            
            if tempController.videoOpen==1
                videoCropRate=tempController.videoCropRate;
                A=size(Uhis);
                step=A(1);
                nodeNum=A(2);
                totalStep=int64(step/videoCropRate);
                UhisCorp=zeros(totalStep,nodeNum,3);
                for i=1:totalStep
                    UhisCorp(i,:,:)=Uhis(videoCropRate*i,:,:);
                end
                obj.Plot_DeformedHis(obj.newNode,UhisCorp) 
            end
            
            if tempController.detailFigOpen==1                
                obj.Plot_Energy(UhisAssemble,energyHisThermal);
            end

            obj.currentU=U;
            
            % 从当前构型出发
            if ~isempty(tempController.finalRotZeroStrain)
                obj.currentRotZeroStrain = tempController.finalRotZeroStrain;
            end
            if ~isempty(tempController.finalSprZeroStrain)
                obj.currentSprZeroStrain = tempController.finalSprZeroStrain;
            end
			
            if isprop(tempController,'updateCurrentAppliedForce') && tempController.updateCurrentAppliedForce ...
                    && ~isempty(tempController.finalAppliedForce)
                obj.currentAppliedForce = tempController.finalAppliedForce;
            end

        end
    end
end