function cut=matched_v13_threshold(s,z)
% 只在标定集上确定分类阈值。三种原始场景的平衡准确率等权。
y=double(s.label);
sc=unique(s.original_scene);
w=zeros(height(s),1);
for name=sc.'
    g=s.original_scene==name;
    for v=[0,1]
        take=g&y==v;
        assert(any(take),'标定的每个场景都需要两种结局。');
        w(take)=(2*v-1)/(2*numel(sc)*nnz(take));
    end
end
assert(all(isfinite(z)));
[a,i]=sort(z(:),'descend');
ends=[find(diff(a)~=0);numel(a)];
q=cumsum(w(i));
[~,j]=max([0;q(ends)]);
if j==1
    cut=Inf;
else
    cut=a(ends(j-1));
end
end
