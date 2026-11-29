% %% plot the deformation history of the simulated results.
% %
% % This funciton plots the deformation history of the simlation results,
% % with an assemble (self-folding) process and another loading process. The
% % function also generates a GIF animation for inspection.
% %
% % Input: 
% %       viewControl: general plotting set up;
% %       newNode: the nodal coordinates;
% %       newPanel: the nodes of each panel;
% %       UhisLoading: the deformation history for loading;
% %       UhisAssemble: the deformation history for self-assemble.
% %
% 
% function Plot_DeformedHis(obj,undeformedNode,UhisLoading)
% 
% View1=obj.viewAngle1;
% View2=obj.viewAngle2;
% Vsize=obj.displayRange;
% Vratio=obj.displayRangeRatio;
% 
% pauseTime=obj.holdTime;
% filename='OriAnimation.gif';
% 
% h=figure;
% % view(View1,View2); 
% % set(gca,'DataAspectRatio',[1 1 1])
% % axis([-0.2*Vsize Vsize -0.2*Vsize Vsize -0.2*Vsize Vsize])
% % axis([-Vsize Vsize -Vsize Vsize -Vsize Vsize])
% 
% B=size(obj.newPanel);
% FaceNum=B(2);
% 
% 
% B=size(UhisLoading);
% Incre=B(1);
% n1=B(2);
% n2=B(3);
% 
% set(gcf, 'color', 'white');
% set(gcf,'position',[obj.x0,obj.y0,obj.width,obj.height])
% faceColor = [0.8, 1.0, 0.58];    
% 
% for i=9 %Incre
%     clf
%     view(View1,View2); 
%     set(gca,'DataAspectRatio',[1 1 1])
%     
%     A=size(Vsize);
%     if A(1)==1    
%         axis([-Vratio*Vsize Vsize -Vratio*Vsize Vsize -Vratio*Vsize Vsize])
%     else
%         axis([Vsize(1) Vsize(2) Vsize(3) Vsize(4) Vsize(5) Vsize(6)])
%     end
%     
%     tempU=zeros(n1,n2);
%     for j=1:n1
%         for k=1:n2
%            tempU(j,k)=UhisLoading(i,j,k);
%         end
%     end
%     deformNode=undeformedNode+tempU;
% %     for j=1:FaceNum
% %         tempPanel=cell2mat(obj.newPanel(j));
% %         patch('Vertices',deformNode,'Faces',tempPanel,...
% %             'FaceColor',faceColor, ...
% %             'FaceAlpha', obj.faceAlphaAnimation);   
% %     end
% 
% for j=1:FaceNum
%     tempPanel=cell2mat(obj.newPanel(j));
%     % 绘制crease区域 grey
%     if j <= 864
%         % 灰色区域
%         obj.faceColorAnimation = [162 175 188] ./ 256;
%     else
%         % 青色区域
%         obj.faceColorAnimation = [0.8, 1.0, 0.58];
%     end
%     
%     % 统一绘制一次 patch
%     patch('Vertices', deformNode, 'Faces', tempPanel, ...
%         'FaceColor', obj.faceColorAnimation, ...
%         'FaceAlpha', obj.faceAlphaAnimation);
% end  
% 
%     if obj.plotBars==1
%         barNum=size(obj.barConnect);
%         barNum=barNum(1);
%         for j=1:barNum
%             node1=deformNode(obj.barConnect(j,1),:);
%             node2=deformNode(obj.barConnect(j,2),:);
%             line([node1(1),node2(1)],...
%                  [node1(2),node2(2)],...
%                  [node1(3),node2(3)],'Color','k');       
% %             if j< (barNum-72)
% %             line([node1(1),node2(1)],...
% %                  [node1(2),node2(2)],...
% %                  [node1(3),node2(3)],'Color','k');
% %             else % (绘制bar)
% %                 line([node1(1),node2(1)],...
% %                  [node1(2),node2(2)],...
% %                  [node1(3),node2(3)],'Color','b', 'LineWidth', 1.5);
% %             end 
%         end
%         %% outer and inner part
% %         NewNode1 = [773 785 791 803 809 821 827 839]';
% %         NewNode2 = [844 856 862 874 880 892 898 910]';
% 
%         %% middle part
%         NewNode1 = [581 599 605 623 629 647 653 671]';
%         NewNode2 = [676 694 700 718 724 742 748 766]';
%         for ii=1:1:size(NewNode1,1)
%             node1=deformNode(NewNode1(ii),:);
%             node2=deformNode(NewNode2(ii),:);
%             line([node1(1),node2(1)],...
%                  [node1(2),node2(2)],...
%                  [node1(3),node2(3)],'Color','k');
%         end 
%         
%     end
%     
%     pause(pauseTime);  
%     
%     frame = getframe(h); 
%     im = frame2im(frame); 
%     [imind,cm] = rgb2ind(im,256); 
%     % Write to the GIF File 
%     if i == 1 
%         imwrite(imind,cm,filename,'gif', 'Loopcount',inf); 
%     else 
%         imwrite(imind,cm,filename,'gif','WriteMode','append','DelayTime', pauseTime); 
%     end 
% end


% %% plot the deformation history of the simulated results.
% %
% % This funciton plots the deformation history of the simlation results,
% % with an assemble (self-folding) process and another loading process. The
% % function also generates a GIF animation for inspection.
% %
% % Input:
% %       viewControl: general plotting set up;
% %       newNode: the nodal coordinates;
% %       newPanel: the nodes of each panel;
% %       UhisLoading: the deformation history for loading;
% %       UhisAssemble: the deformation history for self-assemble.
% %
%
% function Plot_DeformedHis(obj,undeformedNode,UhisLoading)
% 
% View1=obj.viewAngle1;
% View2=obj.viewAngle2;
% Vsize=obj.displayRange;
% Vratio=obj.displayRangeRatio;
% 
% pauseTime=obj.holdTime;
% filename='OriAnimation.gif';
% 
% h=figure;
% % view(View1,View2);
% % set(gca,'DataAspectRatio',[1 1 1])
% % axis([-0.2*Vsize Vsize -0.2*Vsize Vsize -0.2*Vsize Vsize])
% % axis([-Vsize Vsize -Vsize Vsize -Vsize Vsize])
% 
% B=size(obj.newPanel);
% FaceNum=B(2);
% 
% 
% B=size(UhisLoading);
% Incre=B(1);
% n1=B(2);
% n2=B(3);
% 
% set(gcf, 'color', 'white');
% set(gcf,'position',[obj.x0,obj.y0,obj.width,obj.height])
% faceColor = [0.8, 1.0, 0.58];
% % faceAlpha = 0.9;
% 
% 
% for i=75
%     clf
%     view(View1,View2);
%     set(gca,'DataAspectRatio',[1 1 1])
% 
%     A=size(Vsize);
%     if A(1)==1
%         axis([-Vratio*Vsize Vsize -Vratio*Vsize Vsize -Vratio*Vsize Vsize])
%     else
%         axis([Vsize(1) Vsize(2) Vsize(3) Vsize(4) Vsize(5) Vsize(6)])
%     end
% 
%     tempU=zeros(n1,n2);
%     for j=1:n1
%         for k=1:n2
%            tempU(j,k)=UhisLoading(i,j,k);
%         end
%     end
%     deformNode=undeformedNode+tempU;
% 
%     for j=1:FaceNum
%         tempPanel=cell2mat(obj.newPanel(j));
%         patch('Vertices',deformNode,'Faces',tempPanel,...
%             'FaceColor',faceColor, ...
%             'FaceAlpha', obj.faceAlphaAnimation);
%     end
% 
%     if obj.plotBars==1
%         barNum=size(obj.barConnect);
%         barNum=barNum(1);
%         for j=1:barNum
%             node1=deformNode(obj.barConnect(j,1),:);
%             node2=deformNode(obj.barConnect(j,2),:);
%             line([node1(1),node2(1)],...
%                  [node1(2),node2(2)],...
%                  [node1(3),node2(3)],'Color','k');
%         end
%         %% plotting a new bar
%         NewNode1 = [773 785 791 803 809 821 827 839]';
%         NewNode2 = [844 856 862 874 880 892 898 910]';
%         for ii=1:1:size(NewNode1,1)
%             node1=deformNode(NewNode1(ii),:);
%             node2=deformNode(NewNode2(ii),:);
%             line([node1(1),node2(1)],...
%                  [node1(2),node2(2)],...
%                  [node1(3),node2(3)],'Color','k');
%         end
%     end
% 
%     pause(pauseTime);
% 
%     frame = getframe(h);
%     im = frame2im(frame);
%     [imind,cm] = rgb2ind(im,256);
%     % Write to the GIF File
%     if i == 1
%         imwrite(imind,cm,filename,'gif', 'Loopcount',inf);
%     else
%         imwrite(imind,cm,filename,'gif','WriteMode','append','DelayTime', pauseTime);
%     end
% end
% 

%% plot the deployment process
% 
function Plot_DeformedHis(obj,undeformedNode,UhisLoading)

View1=obj.viewAngle1;
View2=obj.viewAngle2;
Vsize=obj.displayRange;
Vratio=obj.displayRangeRatio;

pauseTime=obj.holdTime;
filename='OriAnimation.gif';

h=figure;
B=size(obj.newPanel);
FaceNum=B(2);

B=size(UhisLoading);
Incre=B(1);
n1=B(2);
n2=B(3);

set(gcf, 'color', 'white');
set(gcf,'position',[obj.x0,obj.y0,obj.width,obj.height])
faceColor = [0.8, 1.0, 0.58];
% faceAlpha = 0.9;


for i=1:3:Incre
    clf
    view(View1,View2);
    set(gca,'DataAspectRatio',[1 1 1])
%     view(2);
    A=size(Vsize);
    if A(1)==1
        axis([-Vratio*Vsize Vsize -Vratio*Vsize Vsize -Vratio*Vsize Vsize])
    else
        axis([Vsize(1) Vsize(2) Vsize(3) Vsize(4) Vsize(5) Vsize(6)])
    end
    
    tempU=zeros(n1,n2);
    for j=1:n1
        for k=1:n2
            tempU(j,k)=UhisLoading(i,j,k);
        end
    end
    deformNodeOld=undeformedNode+tempU;
    
    aa = deformNodeOld(:,1);
    bb = -deformNodeOld(:,2);
    cc = deformNodeOld(:,3);
    
    deformNode = [aa, bb, cc];
    
    %% 先绘制曲线
    if obj.plotBars==1
        %% 完整Bars
%         barNum=size(obj.barConnect);
%         barNum=barNum(1);
%         for j=1:barNum
%             node1=deformNode(obj.barConnect(j,1),:);
%             node2=deformNode(obj.barConnect(j,2),:);
% %             line([node1(1),node2(1)],...
% %                 [node1(2),node2(2)],...
% %                 [node1(3),node2(3)],'Color','k');
%             patch([node1(1), node2(1)], ...
%                   [node1(2), node2(2)], ...
%                   [node1(3), node2(3)], ...
%                   'k', 'EdgeAlpha', 0.05, 'FaceAlpha', 0, 'LineWidth', 0.2);
%         end
%         NewNode11 = [773 785 791 803 809 821 827 839]';
%         NewNode22 = [844 856 862 874 880 892 898 910]';
%         for ii=1:1:size(NewNode11,1)
%             node1=deformNode(NewNode11(ii),:);
%             node2=deformNode(NewNode22(ii),:);
%             patch([node1(1), node2(1)], ...
%                   [node1(2), node2(2)], ...
%                   [node1(3), node2(3)], ...
%                   'k', 'EdgeAlpha', 0.05,'LineWidth', 0.2);
%         end
        
        %% all bars
        
        NewNode1 = [578,581,584,587,593,596,599,602,605,608,611,617,620,623,626,629,632,635,641,644,647,650,653,656,659,665,668,671, ...
                        770,773,776,782,785,788,791,794,800,803,806,809,812,818,821,824,827,830,836,839, ...
                            914,917,923,926,929,935,938,941,947,950,953,959]';
                        
        NewNode2 = [673,676,679,682,688,691,694,697,700,703,706,712,715,718,721,724,727,730,736,739,742,745,748,751,754,760,763,766, ...
                        841,844,847,853,856,859,862,865,871,874,877,880,883,889,892,895,898,901,907,910, ...
                            961,964,970,973,976,982,985,988,994,997,1000,1006]';        
                    
        %% 1/4 动态展开图
%         NewNode1 = [578 581 584 587 593 596 599 602 ...
%                         770 773 776 782 785 788 ...
%                             914 917 923 926]';
%         NewNode2 = [673 676 679 682 688 691 694 697 ...
%                         841 844 847 853 858 861 ...
%                             961 964 970 973]';
        for ii=1:1:size(NewNode1,1)
            node1=deformNode(NewNode1(ii),:);
            node2=deformNode(NewNode2(ii),:);
            line([node1(1),node2(1)],...
                [node1(2),node2(2)],...
                [node1(3),node2(3)],'Color','k');
        end
    end

    %% 完整Panels
    for j=1:FaceNum
        tempPanel=cell2mat(obj.newPanel(j));
        patch('Vertices',deformNode,'Faces',tempPanel,...
            'FaceColor',faceColor, 'FaceAlpha', 1.0);
    end
    
    %% FaceNum in 1/4
%     one0 = linspace(7, 48, 42)';
%     one1 = [1; 5; 6];
%     one2 = [49; 53; 54];
%     one  = [one1; one0; one2];
%     
%     two0 = linspace(199, 240, 42)';
%     two1 = [193; 197; 198];
%     two2 = [241; 245; 246];
%     two  = [two1; two0; two2];
%     
%     thr0 = linspace(391, 420, 30)';
%     thr1 = [385; 389; 390];
%     thr2 = [421; 425; 426];
%     thr  = [thr1; thr0; thr2];
%     
%     fou0 = linspace(535, 564, 30)';
%     fou1 = [529; 533; 534];
%     fou2 = [565; 569; 570];
%     fou  = [fou1; fou0; fou2];
%     
%     fiv0 = linspace(679, 696, 18)';
%     fiv1 = [673; 677; 678];
%     fiv2 = [697; 701; 702];
%     fiv  = [fiv1; fiv0; fiv2];
%     
%     six0 = linspace(775, 792, 18)';
%     six1 = [769; 773; 774];
%     six2 = [793; 797; 798];
%     six  = [six1; six0; six2];
%     CreaseNumP = [one; two; thr; fou; fiv; six];
%     
%     oneP = linspace( 865, 896, 32)';
%     twoP = linspace( 993,1024, 32)';
%     thrP = linspace(1121,1144, 24)';
%     fouP = linspace(1217,1240, 24)';
%     fivP = linspace(1313,1328, 16)';
%     sixP = linspace(1377,1392, 16)';
%     PanelNumP = [oneP; twoP; thrP; fouP; fivP; sixP];
%     NewPanel14 = [CreaseNumP; PanelNumP];
%     
%     NewPanel14Num = size(NewPanel14,1);
%     for j=1:NewPanel14Num
%         tempPanel=cell2mat(obj.newPanel(NewPanel14(j)));
%         patch('Vertices',deformNode,'Faces',tempPanel,...
%             'FaceColor',faceColor, 'FaceAlpha', 1.0);
%     end
    
    pause(pauseTime);
    
    frame = getframe(h);
    im = frame2im(frame);
    [imind,cm] = rgb2ind(im,256);
    % Write to the GIF File
    if i == 1
        imwrite(imind,cm,filename,'gif', 'Loopcount',inf);
    else
        imwrite(imind,cm,filename,'gif','WriteMode','append','DelayTime', pauseTime);
    end
end
