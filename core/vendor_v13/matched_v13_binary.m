function [Q,curve] = matched_v13_binary(y,z,cut)
% 并列得分作为同一阈值组，AP 是按召回增量加权的精确率。
m=isfinite(z)&ismember(y,[0,1]);
y=double(y(m)); z=double(z(m));
n=nnz(y==1); o=nnz(y==0);
Q=struct('positives',n,'ordinary',o,'AP',NaN,'AUROC',NaN,'balanced_accuracy',NaN, ...
    'sensitivity',NaN,'specificity',NaN,'TP',NaN,'FP',NaN,'FN',NaN,'TN',NaN);
curve=table();
if n==0 || o==0, return; end
[score,order]=sort(z,'descend');
last=[find(diff(score)~=0);numel(score)];
positive=cumsum(y(order));
tp=positive(last);
fp=last-tp;
rec=[0;tp/n]; fpr=[0;fp/o]; pre=[1;tp./last];
Q.AP=sum(diff(rec).*pre(2:end));
Q.AUROC=trapz(fpr,rec);
if nargin>=3 && ~isnan(cut)
    alarm=z>=cut;
    Q.TP=nnz(alarm&y==1); Q.FP=nnz(alarm&y==0);
    Q.FN=n-Q.TP; Q.TN=o-Q.FP;
    Q.sensitivity=Q.TP/n; Q.specificity=Q.TN/o;
    Q.balanced_accuracy=.5*(Q.sensitivity+Q.specificity);
end
if nargout>1
    curve=table(rec,pre,fpr,[Inf;score(last)],'VariableNames', ...
        {'recall','precision','false_positive_rate','threshold'});
end
end
