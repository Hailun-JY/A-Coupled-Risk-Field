function M = matched_v13_sample_pairs(allPairs,C)
% 横向交互全取。跟车按站点及匹配层分层抽样，并跨用途避免重复正事件。
follow=allPairs.main_scene=="CarFollowing";
keep=~follow;
key=allPairs.dataset+"/"+allPairs.recording+"/"+string(allPairs.positive_event_id);
used=strings(0,1);
stream=RandStream('mt19937ar','Seed',C.seed);
sites=[C.fitSite C.testSite "HighD"];
for j=1:numel(C.tasks)
    for k=1:numel(sites)
        if sites(k)=="HighD"
            domain=allPairs.dataset=="highd";
            n=C.followQuotas(j,2);
        else
            domain=allPairs.dataset=="ngsim" & allPairs.site==sites(k);
            n=C.followQuotas(j,1);
        end
        index=find(follow & domain & allPairs.task==C.tasks(j) & ~ismember(key,used));
        if n==0, continue; end
        assert(numel(index)>=n,'指定任务和站点的跟车候选不足。');
        strata=allPairs.recording(index)+"/"+allPairs.match_level(index);
        orderKey=zeros(numel(index),1);
        for name=unique(strata).'
            group=find(strata==name);
            group=group(randperm(stream,numel(group)));
            orderKey(group)=((1:numel(group))-.5)/numel(group);
        end
        [~,order]=sort(orderKey+1e-9*rand(stream,numel(index),1));
        cut=index(order(1:n));
        keep(cut)=true;
        used=[used;key(cut)]; %#ok<AGROW>
    end
end
M=allPairs(keep,:);
M.split=repmat("HighD_supplement",height(M),1);
M.split(M.dataset=="ngsim"&M.site==C.fitSite)="I80_fit";
M.split(M.dataset=="ngsim"&M.site==C.testSite)="US101_holdout";
assert(nnz(M.main_scene=="CarFollowing")==sum(C.followQuotas(:,1))*2+sum(C.followQuotas(:,2)));
assert(numel(unique(used))==numel(used) && ~any(M.dataset=="ngsim"&M.split=="HighD_supplement"));
end
