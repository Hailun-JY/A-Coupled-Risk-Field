function [E,O,valid] = matched_v13_states(T)
% 统一提取 MATLAB V13 所用 [x,y,vx,vy,heading,length,width]。
q=["x_causal","y_causal","vx_causal","vy_causal","heading_causal","length","width"];
E=double(T{:,"ego_"+q});
O=double(T{:,"target_"+q});
valid=logical(T.ego_causal_ready)&logical(T.target_causal_ready)& ...
    all(isfinite(E),2)&all(isfinite(O),2);
end
