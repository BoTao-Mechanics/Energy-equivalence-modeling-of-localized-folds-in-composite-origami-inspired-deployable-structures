%% Plot the generated meshing of origami
%
% This funciton plots the origami after the meshing is generated. It is
% used for inspection and check the numbering system;
%
% Input:
%       viewControl: general control for plotting;
%       newNode: nodal coordinates of the generated mesh;
%       newPanel: panel setup for the new mesh;
%       barConnect: connectivity of bar elements
%

function Plot_MeshedOrigami(obj)

    figure
    % Plot nodes
    H=plot3(obj.newNode(:,1)',obj.newNode(:,2)',obj.newNode(:,3)','.');
    hold on;
    view(obj.viewAngle1,obj.viewAngle2); 
    set(gcf, 'color', 'white');
    set(gcf,'position',[obj.x0,obj.y0,obj.width,obj.height])
    set(gca,'DataAspectRatio',[1 1 1]);
    
    % Set axis
    if numel(obj.displayRange) == 1    
        axis([-obj.displayRangeRatio*obj.displayRange ... 
              obj.displayRange -obj.displayRangeRatio*obj.displayRange ... 
              obj.displayRange -obj.displayRangeRatio*obj.displayRange ...
              obj.displayRange]);
    else
        axis(obj.displayRange);
    end
    
    % Number nodes
    N = size(obj.newNode,1);
    Sequence = arrayfun(@num2str, 1:N, 'UniformOutput', false);
    if obj.showNumber==1
        text(obj.newNode(:,1)',obj.newNode(:,2)',obj.newNode(:,3)',Sequence);
    end
    
    % Number bars (if node numbers not shown)
    if obj.showNumber==0
        Nbar = size(obj.barConnect,1);
        for i=1:Nbar
            x=mean(obj.newNode(obj.barConnect(i,:),1));
            y=mean(obj.newNode(obj.barConnect(i,:),2));
            z=mean(obj.newNode(obj.barConnect(i,:),3));
            text(x,y,z,num2str(i),'Color','blue');
        end
    end
    
    % Plot Panels with numbering
%     FaceNum = numel(obj.newPanel);
%     for i=1:FaceNum
%         tempPanel=cell2mat(obj.newPanel(i));
%         % Draw panel
%         patch('Vertices',obj.newNode,'Faces',tempPanel,...
%               'EdgeColor',[0.5 0.5 0.5],...
%               'FaceColor',obj.faceColorNumbering, ...
%               'FaceAlpha',obj.faceAlphaNumbering);
%         % Compute centroid for text label
%         x = mean(obj.newNode(tempPanel,1));
%         y = mean(obj.newNode(tempPanel,2));
%         z = mean(obj.newNode(tempPanel,3));
%         % Display panel number
%         text(x,y,z,num2str(i),'Color','red','FontSize',10);
%     end
    
    % Plot bars
    if obj.plotBars==1
        barNum = size(obj.barConnect,1);
        for j=1:barNum
            node1 = obj.newNode(obj.barConnect(j,1),:);
            node2 = obj.newNode(obj.barConnect(j,2),:);
            if obj.barType(j) == obj.carbonBarType
                c = [0.0 0.1 0.9];
                lw = 2.0;
            else
                c = [0.5 0.5 0.5];
                lw = 0.5;
            end
            line([node1(1),node2(1)],...
                 [node1(2),node2(2)],...
                 [node1(3),node2(3)],'Color',c,'LineWidth',lw);
        end
    end
end