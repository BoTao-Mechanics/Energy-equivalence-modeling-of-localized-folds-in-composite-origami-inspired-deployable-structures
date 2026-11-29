function result=Postprocess_Natural_TRAC_Torsion(ori,nr)
% Small-rotation torsion test of planar N5B8 natural TRAC surrogate.
% Reports torque, end-to-end twist and apparent GJ in SI units.
% All node coordinates should be [m], forces [N].
    a=ori.naturalTRACAxis(:); 
    a=a/norm(a);
    t=ori.naturalTRACTransverse(:);
    t=t-a*(a'*t);
    t=t/norm(t);
    n=cross(a,t);
    P=ori.newNode;
    x=P*a; 
    L=max(x)-min(x);
    tol=1e-8*L;
    left=find(abs(x-min(x))<tol);
    right=find(abs(x-max(x))<tol);
    if numel(left)~=2 || numel(right)~=2
        error('Expected two boundary nodes per section.');
    end
    Uhis=nr.Uhis;
    Nsteps=size(Uhis,1);
    output=zeros(Nsteps,5);
    % In the supplied example F is along the out-of-plane normal Z.
    % nr.load columns are [node, Fx, Fy, Fz]; Fx and Fy are zero.
    transverse=P*t;
    torqueStep=sum(nr.load(:,4).*(transverse(nr.load(:,1))- ...
       mean(transverse(right))));
    if abs(torqueStep)<eps
        error('Zero applied torque.');
    end
    for k=1:Nsteps
        U=squeeze(Uhis(k,:,:));
        phiLeft=fitSectionAngle(P(left,:),U(left,:),t,n);
        phiRight=fitSectionAngle(P(right,:),U(right,:),t,n);
        phi=atan2(sin(phiRight-phiLeft),cos(phiRight-phiLeft));
        torque=k*torqueStep;
        if abs(phi)>eps
            GJ=torque*L/phi;
        else
            GJ=NaN;
        end
        output(k,:)=[torque,phiLeft,phiRight,phi,GJ];
    end
    result=struct('data',output,'GJ_Nm2',output(end,5), ...
                  'GJ_target_Nm2',ori.naturalTRACGJ, ...
                  'diagnostics',ori.naturalTRACTorsionDiagnostics);
    fprintf('\nNatural TRAC torsion result:\n');
    fprintf('  L = %.7g m, T = %.7g Nm, phi = %.7g rad\n', ...
            L,output(end,1),output(end,4));
        
    fprintf('  GJ (nonlinear loaded end response) = %.7g Nm^2\n',output(end,5));
    fprintf('  GJ target (composite section)       = %.7g Nm^2\n',ori.naturalTRACGJ);
    fprintf('  Relative deviation                  = %.4g %%\n', ...
            100*(output(end,5)/ori.naturalTRACGJ-1));
    fid=fopen('Natural_TRAC_Torsion_History.csv','w');
    fprintf(fid,'torque_Nm,phi_left_rad,phi_right_rad,delta_phi_rad,GJ_Nm2\n');
    fclose(fid);
    dlmwrite('Natural_TRAC_Torsion_History.csv',output, ...
             '-append','delimiter',',','precision','%.12g');
end

function angle=fitSectionAngle(P,U,t,n)
    % Geometric rotation of the transverse chord in its t-n plane.
    a=P(2,:)-P(1,:);
    b=(P(2,:)+U(2,:))-(P(1,:)+U(1,:));
    aa=[dot(a,t),dot(a,n)];bb=[dot(b,t),dot(b,n)];
    angle=atan2(aa(1)*bb(2)-aa(2)*bb(1),dot(aa,bb));
end
