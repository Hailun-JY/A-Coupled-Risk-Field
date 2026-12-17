function G = matched_v13_geometry(E,O,t,P)
% 每个锚点用当时已观测的状态作恒速外推。这里批量计算 V13 车心分量
% 所需的几何量，空间场仍调用原来的 bounded_risk_field_v4。
E=double(E); O=double(O); t=double(t(:).');
assert(size(E,2)==7 && isequal(size(E),size(O)) && t(1)==0 && all(diff(t)>0), ...
    '需要同步的两车状态及自零起算的外推网格。');
assert(all(isfinite(E(:))) && all(isfinite(O(:))) && all(E(:,6:7)>0,'all') && all(O(:,6:7)>0,'all'));
v=O(:,3:4)-E(:,3:4);
r=O(:,1:2)-E(:,1:2);
x=r(:,1)+v(:,1)*t;
y=r(:,2)+v(:,2)*t;
ce=cos(E(:,5)); se=sin(E(:,5));
co=cos(O(:,5)); so=sin(O(:,5));
Le=E(:,6)/2; We=E(:,7)/2; Lo=O(:,6)/2; Wo=O(:,7)/2;
xe=ce.*x+se.*y; ye=-se.*x+ce.*y;
xo=co.*x+so.*y; yo=-so.*x+co.*y;
cd=cos(O(:,5)-E(:,5)); sd=sin(O(:,5)-E(:,5));
d=clearance(xe,ye,xo,yo,Le,We,Lo,Wo,cd,sd);

C=P.field.cognitive;
G.occ=C.occupancyPeak*exp(-.5*((xo./(Le+Lo+C.occupancyLongBuffer_m)).^2+ ...
    (yo./(We+Wo+C.occupancyLatBuffer_m)).^2));
dist=hypot(x,y);
G.approach=max(0,-(x.*v(:,1)+y.*v(:,2))./max(dist,1e-8));
G.side=abs(ye)-We-Wo;
G.distFromBody=max(dist-Le-Lo,0);
G.clearance=d;
% 在本车车心，沿两车连线的坐标为负的半中心距，垂直坐标为零。
G.closingSpatial=on_axis_kernel(dist,Le+Lo,C.instantaneousClosing.spatial.endTaper_m);
G.conflictSpatial=G.closingSpatial;
if C.instantaneousClosing.spatial.endTaper_m~=P.field.interactionSpatial.endTaper_m
    G.conflictSpatial=on_axis_kernel(dist,Le+Lo,P.field.interactionSpatial.endTaper_m);
end
G.ttc=contact_time(r,v,ce,se,co,so,Le,We,Lo,Wo,cd,sd);
G.times=t;
end

function K=on_axis_kernel(L,halfLengths,endTaper)
s=-.5*L;
sigma=max(.5*L,.5*halfLengths);
atMid=1./(1+exp(-.5*L/endTaper));
endWindow=.5./(1+exp(-L/endTaper));
K=min(1,exp(-.5*(s./sigma).^2).*endWindow./max(atMid.^2,eps));
end

function d=clearance(xe,ye,xo,yo,Le,We,Lo,Wo,c,s)
% 旋转矩形分离时，从双方各顶点到对方矩形的最短距离即轮廓净距。
d=inf(size(xe));
for a=[-1 1]
    for b=[-1 1]
        tx=xe+a*Lo.*c-b*Wo.*s;
        ty=ye+a*Lo.*s+b*Wo.*c;
        ex=-xo+a*Le.*c+b*We.*s;
        ey=-yo-a*Le.*s+b*We.*c;
        d=min(d,hypot(max(abs(tx)-Le,0),max(abs(ty)-We,0)));
        d=min(d,hypot(max(abs(ex)-Lo,0),max(abs(ey)-Wo,0)));
    end
end
u=abs(c); w=abs(s);
overlap=abs(xe)<=Le+Lo.*u+Wo.*w & abs(ye)<=We+Lo.*w+Wo.*u & ...
        abs(xo)<=Lo+Le.*u+We.*w & abs(yo)<=Wo+Le.*w+We.*u;
d(overlap)=0;
end

function t=contact_time(r,v,ce,se,co,so,Le,We,Lo,Wo,c,s)
% 基线使用相同单向状态与车身形状，滑动分离轴求首次同时占用。
dx=r(:,1); dy=r(:,2); vx=v(:,1); vy=v(:,2);
q=[dx.*ce+dy.*se, -dx.*se+dy.*ce, dx.*co+dy.*so, -dx.*so+dy.*co];
w=[vx.*ce+vy.*se, -vx.*se+vy.*ce, vx.*co+vy.*so, -vx.*so+vy.*co];
c=abs(c); s=abs(s);
b=[Le+Lo.*c+Wo.*s, We+Lo.*s+Wo.*c, Lo+Le.*c+We.*s, Wo+Le.*s+We.*c];
still=abs(w)<1e-10;
w(still)=1;
t1=(-b-q)./w; t2=(b-q)./w;
entry=min(t1,t2); exit=max(t1,t2);
entry(still)=-Inf; exit(still)=Inf;
bad=any(still & abs(q)>b,2);
t=max([zeros(size(dx)),entry],[],2);
t(bad | t>min(exit,[],2))=Inf;
end
