function [theta,results] = matched_v13_fit(G,s,P,C)
% 用 I-80 严格配对的阶段识别样本选择一组参数。
% 先搜索时域、冲突核和权重，再补搜接近核并复查权重。
assert(all(s.site==C.fitSite & s.task=="recognition" & s.match_level=="initial_matched"));
[~,base]=matched_v13_params(P);
scene=unique(s.original_scene);
y=double(s.label);
assert(all(ismember(["CarFollowing","LaneChange","FrontCutIn"],scene)));
a=find(y==1); b=find(y==0);
[~,i]=sort(s.match_id(a)); [~,j]=sort(s.match_id(b));
a=a(i); b=b(j);
assert(isequal(s.match_id(a),s.match_id(b)));
weights=base(2:4);
for occ=[0 .5 1 2 3]
    for c=[0 1.5 3 4.5 6 7.5 9]
        f=9-occ-c;
        if f>=0, weights(end+1,:)=[occ,c,f]; end %#ok<AGROW>
    end
end
weights=unique(weights,'rows','stable');
conf=[base(8:10); .9 6 .45; 1.6 8 .65; 3.0 14 1.4];
x=zeros(0,10); metric=zeros(0,2); macro=zeros(0,numel(scene)); steps=strings(0,1);
add(base,1,"native");
for h=C.horizons_s
    for j=1:size(conf,1)
        q=base; q(1)=h; q(8:10)=conf(j,:);
        add(q,weights,"horizon_conflict_weights");
    end
end
choices=top_shapes(6,[1,8:10]);
for k=choices.'
    q=x(k,:);
    for v0=[.5,base(5),2.6]
        for lat=[.15,base(6),.90]
            for range=[9,base(7),30]
                u=q; u(5:7)=[v0,lat,range];
                add(u,u(2:4),"closing_kernel");
            end
        end
    end
end
choices=top_shapes(4,[1,5:10]);
for k=choices.'
    add(x(k,:),weights,"recheck_weights");
end
[~,o]=sortrows(metric,[-1 -2]);
best=o(1);
theta=x(best,:);
names={'horizon_s','weight_occupancy','weight_closing','weight_conflict', ...
    'approach_center_mps','lateral_buffer_m','closing_range_m', ...
    'conflict_safe_m','conflict_far_m','conflict_scale_m'};
results=array2table(x,'VariableNames',names);
results.search_stage=steps;
results.macro_AP=metric(:,1);
results.pair_win=metric(:,2);
for k=1:numel(scene)
    results.("AP_"+scene(k))=macro(:,k);
end
results.selected=false(height(results),1);
results.selected(best)=true;

    function add(q,w,tag)
        if isscalar(w), w=q(2:4); end
        p=matched_v13_params(P,q);
        A=matched_v13_sources(G,p);
        for ii=1:size(w,1)
            row=q; row(2:4)=w(ii,:);
            if ismember(row,x,'rows'), continue; end
            z=matched_v13_path_score(A,w(ii,:));
            res=zeros(1,numel(scene));
            for m=1:numel(scene)
                g=s.original_scene==scene(m);
                A0=matched_v13_binary(y(g),z(g));
                res(m)=A0.AP;
            end
            win=mean(double(z(a)>z(b))+.5*double(z(a)==z(b)));
            x(end+1,:)=row;
            metric(end+1,:)=[mean(res),win];
            macro(end+1,:)=res;
            steps(end+1,1)=tag;
        end
    end

    function chosen=top_shapes(n,columns)
        [~,ord]=sortrows(metric,[-1 -2]);
        [~,ii]=unique(x(ord,columns),'rows','stable');
        chosen=ord(ii(1:min(n,numel(ii))));
    end
end
