function [F,S]=ui_score_catalog(T,I,C)
% 用单向重构状态批量评分；输出报警与独立标签分列保存。
startup_urgent_project();if nargin<3,C=ui_config();end
P=matched_v13_params([],C.theta);
assert(any(strcmp(C.qualityPolicy,{'flag','exclude_reverse'})),'未知质量处理策略。');
frames=cell(height(I),1);summary=cell(height(I),1);
for j=1:height(I)
    V=ui_pair_rows(T,I(j,:));n=height(V);
    assert(n>0,'车对%s没有同步帧。',I.pair_id(j));
    fields={'x_m','y_m','vx_mps','vy_mps','heading_rad','length_m','width_m'};
    E=V{:,strcat('ego_',fields)};O=V{:,strcat('target_',fields)};
    ready=V.ego_ready==1 & V.target_ready==1 & all(isfinite([E O]),2) & all([E(:,6:7),O(:,6:7)]>0,2);
    forwardE=sum(E(:,3:4).*[cos(E(:,5)),sin(E(:,5))],2);
    forwardO=sum(O(:,3:4).*[cos(O(:,5)),sin(O(:,5))],2);
    reverse=forwardE<0 | forwardO<0;valid=ready;
    if strcmp(C.qualityPolicy,'exclude_reverse'),valid=valid & ~reverse;end
    z=nan(n,9); % S、当前场值、tau*、O*、C*、B*、当前净距、径向接近、二维TTC。
    if any(valid)
        G=matched_v13_geometry(E(valid,:),O(valid,:),P.times,P);
        [A,s,k]=matched_v13_sources(G,P);
        idx=sub2ind(size(A(:,:,1)),(1:nnz(valid)).',k);
        peak=zeros(nnz(valid),3);
        for m=1:3,a=A(:,:,m);peak(:,m)=a(idx);end
        current=-expm1(-A(:,1,1)*C.theta(2)-A(:,1,2)*C.theta(3)-A(:,1,3)*C.theta(4));
        z(valid,:)=[s,current,reshape(G.times(k),[],1),peak,G.clearance(:,1),G.approach(:,1),G.ttc];
    end
    names={'model_score','current_field','tau_star_s','O_star','C_star','B_star','clearance_m','approach_mps','ttc_2d_s'};
    f=[V,array2table(z,'VariableNames',names)];
    f.pair_id=repmat(I.pair_id(j),n,1);f.label=repmat(I.label(j),n,1);
    f.scorable=valid;f.reverse_motion_flag=reverse;
    f.model_alarm=nan(n,1);f.model_alarm(valid)=f.model_score(valid)>=C.threshold;
    frames{j}=f;
    k=find(abs(V.time_s-I.reference_s(j))<1e-6);ref=NaN;
    if numel(k)==1,ref=f.model_score(k);end
    s=I(j,:);s.synchronized_frames=n;s.scored_frames=nnz(valid);s.reverse_flagged_frames=nnz(reverse);
    s.reference_score=ref;s.reference_alarm=double(ref>=C.threshold);
    if ~isfinite(ref),s.reference_alarm=NaN;end
    s.peak_score=max(f.model_score,[],'omitnan');s.quality_policy=string(C.qualityPolicy);
    summary{j}=s;
end
F=vertcat(frames{:});S=vertcat(summary{:});
end
