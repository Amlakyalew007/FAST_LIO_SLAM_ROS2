#pragma once

#include <cassert>
#include <stdexcept>
#include <vector>
#include <cstddef>

#include "sc_pgo_ros2/nanoflann.hpp" // matches your include layout

// A simple vector-of-vectors adaptor for nanoflann (no data duplication).
template <
  class VectorOfVectorsType,
  typename num_t     = double,
  int DIM            = -1,
  class Distance     = nanoflann::metric_L2,
  typename IndexType = size_t
>
struct KDTreeVectorOfVectorsAdaptor
{
  using self_t   = KDTreeVectorOfVectorsAdaptor<VectorOfVectorsType,num_t,DIM,Distance>;
  using metric_t = typename Distance::template traits<num_t,self_t>::distance_t;
  using index_t  = nanoflann::KDTreeSingleIndexAdaptor< metric_t, self_t, DIM, IndexType >;

  index_t* index;                // kd-tree index
  const VectorOfVectorsType &m_data;

  KDTreeVectorOfVectorsAdaptor(const size_t /* dimensionality */,
                               const VectorOfVectorsType &mat,
                               const int leaf_max_size = 10)
    : m_data(mat)
  {
    assert(!mat.empty() && !mat[0].empty());
    const size_t dims = mat[0].size();
    if (DIM>0 && static_cast<int>(dims) != DIM)
      throw std::runtime_error("Data set dimensionality != template DIM");
    index = new index_t(static_cast<int>(dims), *this, nanoflann::KDTreeSingleIndexAdaptorParams(leaf_max_size));
    index->buildIndex();
  }

  ~KDTreeVectorOfVectorsAdaptor() { delete index; }

  // Query 'num_closest' nearest neighbors for the supplied query_point (array)
  inline void query(const num_t *query_point,
                    const size_t num_closest,
                    IndexType *out_indices,
                    num_t *out_distances_sq,
                    const int /*nChecks_IGNORED*/ = 10) const
  {
    nanoflann::KNNResultSet<num_t,IndexType> resultSet(num_closest);
    resultSet.init(out_indices, out_distances_sq);
    index->findNeighbors(resultSet, query_point, nanoflann::SearchParams());
  }

  // === Interface required by nanoflann::KDTreeSingleIndexAdaptor ===
  inline size_t kdtree_get_point_count() const { return m_data.size(); }

  inline num_t kdtree_get_pt(const size_t idx, const size_t dim) const {
    return m_data[idx][dim];
  }

  template <class BBOX>
  bool kdtree_get_bbox(BBOX&) const { return false; }

  // convenience
  inline const self_t& derived() const { return *this; }
  inline       self_t& derived()       { return *this; }
};
