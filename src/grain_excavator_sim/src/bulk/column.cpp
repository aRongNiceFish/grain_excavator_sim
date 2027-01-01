#include "layer.hpp"
#include <iostream>
#include <iomanip>

// Comma-separated profiles of the central row after release of a square column.
int main() {
  using namespace grain::bulk;
  Layer layer(121,.05);
  for (int k=0;k<layer.n*layer.n;++k)
    if (std::max(std::abs(layer.x(k)),std::abs(layer.y(k)))<.4) layer.h[k]=1.;
  const double initial=layer.volume();
  std::cout<<"time_s,x_m,height_m,total_kg,relative_error\n"<<std::setprecision(12);
  for (int t=0;t<=60;++t) {
    const double v=layer.volume();
    for (int i=0;i<layer.n;++i)
      std::cout<<t*.05<<','<<layer.x(i)<<','<<layer.h[layer.n*(layer.n/2)+i]<<','
               <<v*layer.material.density<<','<<(v-initial)/initial<<'\n';
    if (t<60) layer.step(.05);
  }
}
